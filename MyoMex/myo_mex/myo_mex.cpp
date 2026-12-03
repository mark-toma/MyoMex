// comment the following line to remove debug output via mexPrintf()
//#define DEBUG_MYO_MEX
#ifdef DEBUG_MYO_MEX
#define DB_MYO_MEX(fmt, ...) mexPrintf(fmt, ##__VA_ARGS__)
#else
#define DB_MYO_MEX(fmt, ...)
#endif

#include <mex.h>          // mex api
#include <windows.h>      // win api for threading support
#include <process.h>      // process/thread support
#include <queue>          // standard type for fifo queue
#include <exception>      // std::exception, thrown by the Myo SDK on errors
#include <stdio.h>        // snprintf
#include "myo/myo.hpp"
#include "myo_class.hpp"

// macros
// Number of samples that can be read from a queue holding count samples while
// leaving READ_BUFFER samples behind. count is unsigned, so compare before
// subtracting: (count-READ_BUFFER) would wrap around to ~4e9 when count<2.
#define READABLE_COUNT(count) (((count)>READ_BUFFER)?((count)-READ_BUFFER):(0))

// indeces of output args (into plhs[*])
#define DATA_STRUCT_OUT_NUM    0

// indeces of data fields into data output struct
#define QUAT_FIELD_NUM        0
#define GYRO_FIELD_NUM        1
#define ACCEL_FIELD_NUM       2
#define POSE_FIELD_NUM        3
#define ARM_FIELD_NUM         4
#define XDIR_FIELD_NUM        5
#define EMG_FIELD_NUM         6
#define NUM_FIELDS            7
const char* output_fields[] = {"quat","gyro","accel","pose","arm","xDir","emg"};

// program behavior parameters
#define STREAMING_TIMEOUT    5
#define INIT_DELAY        1000
#define RESTART_DELAY      500
#define READ_BUFFER          2

// program state
volatile bool runThreadFlag = false;

// global data
DataCollector collector;
myo::Hub* pHub = NULL;
myo::Myo* pMyo = NULL;

unsigned int countMyosRequired = 1;

// threading
unsigned int threadID;
HANDLE hThread;
HANDLE hMutex;

// streaming thread failure, written by the thread and read by
// get_streaming_data, both while holding hMutex
volatile bool threadFailed = false;
char threadErrMsg[256] = "";

// thread routine
unsigned __stdcall runThreadFunc( void* pArguments ) {
  while ( runThreadFlag ) { // unset isStreaming to terminate thread
    // acquire lock then write data into queue
    DWORD dwWaitResult;
    dwWaitResult = WaitForSingleObject(hMutex,INFINITE);
    switch (dwWaitResult)
    {
      case WAIT_OBJECT_0: // The thread got ownership of the mutex
        // --- CRITICAL SECTION - holding lock
        // runOnce throws when libmyo reports an error. An exception that
        // escapes this thread terminates MATLAB, so catch it, keep its
        // message for get_streaming_data to report, and end the thread.
        try {
          pHub->runOnce(STREAMING_TIMEOUT); // run callbacks to collector
        } catch (const std::exception& e) {
          snprintf(threadErrMsg,sizeof(threadErrMsg),"%s",e.what());
          threadFailed = true;
        } catch (...) {
          snprintf(threadErrMsg,sizeof(threadErrMsg),"unknown exception");
          threadFailed = true;
        }
        // END CRITICAL SECTION - release lock
        if (! ReleaseMutex(hMutex)) { return FALSE; } // acquired bad mutex
        if (threadFailed) { return FALSE; } // reported by get_streaming_data
        break;
      case WAIT_ABANDONED:
        return FALSE; // acquired bad mutex
    }
  } // end thread and return
  _endthreadex(0); //
  return 0;
}

// These functions allocate and assign mxArray to return output to MATLAB
// Pseudo example usage:
//   mxArray* outData[...];
//   makeOutputXXX(outData,...);
//   fillOutputXXX(outData,...);
//   // then assign matrices in outData to a MATLAB struct
//   plhs[...] = mxCreateStructMatrix(...);
//   assnOutputStruct(plhs[...],outData,...);
// Note: The size of outData must be consistent with hard code in the
//   makeOutdataXXX and fillOutdataXXX functions.
void makeOutputIMU(mxArray *outData[], unsigned int sz) {
  outData[QUAT_FIELD_NUM]   = mxCreateNumericMatrix(sz,4,mxDOUBLE_CLASS,mxREAL);
  outData[GYRO_FIELD_NUM]   = mxCreateNumericMatrix(sz,3,mxDOUBLE_CLASS,mxREAL);
  outData[ACCEL_FIELD_NUM]  = mxCreateNumericMatrix(sz,3,mxDOUBLE_CLASS,mxREAL);
  outData[POSE_FIELD_NUM]        = mxCreateNumericMatrix(sz,1,mxDOUBLE_CLASS,mxREAL);
  outData[ARM_FIELD_NUM]         = mxCreateNumericMatrix(sz,1,mxDOUBLE_CLASS,mxREAL);
  outData[XDIR_FIELD_NUM]        = mxCreateNumericMatrix(sz,1,mxDOUBLE_CLASS,mxREAL);
}
void makeOutputEMG(mxArray *outData[], unsigned int sz) {
  outData[EMG_FIELD_NUM]         = mxCreateNumericMatrix(sz,8,mxDOUBLE_CLASS,mxREAL);
}
void fillOutputIMU(mxArray *outData[], FrameIMU f,
        unsigned int row,unsigned int sz) {
  *( mxGetPr(outData[QUAT_FIELD_NUM])  + row+sz*0 ) = f.quat.w();
  *( mxGetPr(outData[QUAT_FIELD_NUM])  + row+sz*1 ) = f.quat.x();
  *( mxGetPr(outData[QUAT_FIELD_NUM])  + row+sz*2 ) = f.quat.y();
  *( mxGetPr(outData[QUAT_FIELD_NUM])  + row+sz*3 ) = f.quat.z();
  *( mxGetPr(outData[GYRO_FIELD_NUM])  + row+sz*0 ) = f.gyro.x();
  *( mxGetPr(outData[GYRO_FIELD_NUM])  + row+sz*1 ) = f.gyro.y();
  *( mxGetPr(outData[GYRO_FIELD_NUM])  + row+sz*2 ) = f.gyro.z();
  *( mxGetPr(outData[ACCEL_FIELD_NUM]) + row+sz*0 ) = f.accel.x();
  *( mxGetPr(outData[ACCEL_FIELD_NUM]) + row+sz*1 ) = f.accel.y();
  *( mxGetPr(outData[ACCEL_FIELD_NUM]) + row+sz*2 ) = f.accel.z();
  *( mxGetPr(outData[POSE_FIELD_NUM])  + row )       = f.pose.type();
  *( mxGetPr(outData[ARM_FIELD_NUM])   + row )       = f.arm;
  *( mxGetPr(outData[XDIR_FIELD_NUM])  + row )       = f.xDir;
}
void fillOutputEMG(mxArray *outData[], FrameEMG f,
        unsigned int row,unsigned int sz) {
  int jj = 0;
  for (jj;jj<8;jj++)
    *( mxGetPr(outData[EMG_FIELD_NUM]) + row+sz*jj ) = f.emg[jj];
}
void assnOutputStruct(mxArray *s, mxArray *d[], int id) {
  int ii = 0;
  for (ii;ii<NUM_FIELDS;ii++) {
    DB_MYO_MEX("Setting field %d of struct element %d\n",ii+1,id);
    mxSetFieldByNumber(s,id-1,ii,d[ii]);
  }
}


void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
  
  // check for proper number of arguments
  if( nrhs<1 )
    mexErrMsgTxt("myo_mex requires at least one input.");
  if ( !mxIsChar(prhs[0]) )
    mexErrMsgTxt("myo_mex requires a char command as the first input.");
  if(nlhs>1)
    mexErrMsgTxt("myo_mex cannot provide the specified number of outputs.");
  
  char* cmd = mxArrayToString(prhs[0]);
  
  if ( !strcmp("init",cmd) ) {
    // ----------------------------------------- myo_mex init -------------
    if ( mexIsLocked() )
      mexErrMsgTxt("myo_mex is already initialized.\n");
    if ( nrhs<2 )
      mexErrMsgTxt("myo_mex init requires 2 inputs.\n");
    if( !mxIsDouble(prhs[1]) || mxIsComplex(prhs[1]) ||
            !(mxGetM(prhs[1])==1 && mxGetM(prhs[1])==1) )
      mexErrMsgTxt("myo_mex init requires a numeric scalar countMyos as the second input.");
    
    // Start from a clean collector (no MyoData left from a previous Hub)
    collector.reset();

    // Get input counyMyos and set up collector accordingly
    countMyosRequired = *mxGetPr(prhs[1]);
    if (countMyosRequired==1)
      collector.addEmgEnabled = true;

    // The Myo SDK reports errors by throwing C++ exceptions (e.g. when Myo
    // Connect is not running). An exception that escapes mexFunction
    // terminates MATLAB, so the SDK calls are guarded and their errors are
    // raised as MATLAB errors after cleaning up. mexErrMsgTxt is never
    // called inside the try block.
    char errMsg[256] = "";
    pHub = NULL;
    pMyo = NULL;
    try {
      // Instantiate a Hub and get a Myo
      pHub = new myo::Hub("com.mark-toma.myo_mex");
      pMyo = pHub->waitForMyo(5);
      if ( pMyo ) {
        // configure myo and hub
        pHub->setLockingPolicy(myo::Hub::lockingPolicyNone); // TODO: What does this do?
        pHub->addListener(&collector);
        // Let Hub run callbacks on collector so we can figure out how many
        // Myos are connected to Myo Connect so we can assert countMyosRequired
        pHub->run(INIT_DELAY);
      }
    } catch (const std::exception& e) {
      snprintf(errMsg,sizeof(errMsg),"Myo SDK error during init: %s",e.what());
    }
    bool myoFound = (pMyo != NULL);
    if ( errMsg[0] || !myoFound || countMyosRequired!=collector.getCountMyos() ) {
      // don't leave a live Hub behind when init fails
      if (pHub!=NULL)
        delete pHub;
      pHub = NULL;
      pMyo = NULL;
      collector.reset();
      if ( errMsg[0] )
        mexErrMsgTxt(errMsg);
      if ( !myoFound )
        mexErrMsgTxt("Myo failed to init!");
      mexErrMsgTxt("myo_mex failed to initialize with countMyos.\n");
    }

    // instantiate mutex
    hMutex = CreateMutex(NULL,FALSE,NULL);
    if (hMutex == NULL) {
      delete pHub;
      pHub = NULL;
      pMyo = NULL;
      collector.reset();
      mexErrMsgTxt("Failed to set up mutex.\n");
    }
    
    // Flush the data queues with syncDataSources
    // Note: This pops the oldest samples of data off the front of all
    //   queues until only the most recent data remains
    collector.syncDataSources();
    
    // At this point we don't anticipate and errors, so we commit to
    // locking this file's memory
    // Note: The mexLock status is used to determine the initialization
    //   state in other calls
    mexLock();
    
  } else if ( !strcmp("start_streaming",cmd) ) {
    // ----------------------------------------- myo_mex start_streaming --
    if ( !mexIsLocked() )
      mexErrMsgTxt("myo_mex is not initialized.\n");
    if ( runThreadFlag )
      mexErrMsgTxt("myo_mex is already streaming.\n");
    if ( nlhs>0 )
      mexErrMsgTxt("myo_mex too many outputs specified.\n");
    
    collector.addDataEnabled = true; // lets collector handle data events
    // dispatch concurrent task
    threadFailed = false; // no thread is running, so no lock is needed here
    threadErrMsg[0] = '\0';
    runThreadFlag = true;
    hThread = (HANDLE)_beginthreadex( NULL, 0, &runThreadFunc, NULL, 0, &threadID );
    if ( !hThread )
      mexErrMsgTxt("Failed to create streaming thread!\n");
    DB_MYO_MEX("myo_mex start_streaming:\n\tSuccess\n");
    
  } else if ( !strcmp("get_streaming_data",cmd) ) {
    // ----------------------------------------- myo_mex get_streaming_data
    if ( !mexIsLocked() )
      mexErrMsgTxt("myo_mex is not initialized.\n");
    if ( !runThreadFlag )
      mexErrMsgTxt("myo_mex is not streaming.\n");
    if ( nlhs>1 )
      mexErrMsgTxt("myo_mex too many outputs specified.\n");
    
    // Get ahold of the lock before touching collector. The streaming thread
    // changes knownMyos (onConnect/onDisconnect) and the data queues while
    // it holds this lock, so reading them without it races with a Myo
    // disconnecting and can dereference a removed MyoData (crashes MATLAB).
    // The lock is held until the queues are drained; release it before any
    // mexErrMsgTxt, which does not return.
    DWORD dwWaitResult;
    dwWaitResult = WaitForSingleObject(hMutex,INFINITE);
    if ( dwWaitResult == WAIT_ABANDONED ) {
      ReleaseMutex(hMutex);
      mexErrMsgTxt("Acquired abandoned lock\n");
    } else if ( dwWaitResult != WAIT_OBJECT_0 ) {
      mexErrMsgTxt("Failed to acquire lock\n");
    }
    // --- CRITICAL SECTION - holding lock

    // Report a Myo SDK error caught by the streaming thread (which has
    // already ended) as a MATLAB error, like a lost Myo
    if ( threadFailed ) {
      char errMsg[320];
      snprintf(errMsg,sizeof(errMsg),"myo_mex streaming thread failed: %s\n",threadErrMsg);
      ReleaseMutex(hMutex);
      mexErrMsgTxt(errMsg);
    }

    // Verify that collector still has all of its Myos, otherwise error out
    unsigned int countMyos = collector.getCountMyos();
    if ( countMyos != countMyosRequired ) {
      ReleaseMutex(hMutex);
      mexErrMsgTxt("myo_mex countMyos is inconsistent with initialization... We lost a Myo!");
    }

    // Declarations and initializations and stuff
    unsigned int iiIMU1=0; // Index into output matrices when reading queue
    unsigned int iiEMG1=0;
    unsigned int iiIMU2=0;
    unsigned int iiEMG2=0;
    unsigned int szIMU1 = 0; // Size of samples to read from queue
    unsigned int szEMG1 = 0;
    unsigned int szIMU2 = 0;
    unsigned int szEMG2 = 0;
    FrameIMU frameIMU1, frameIMU2; // Data structures returned from queue read
    FrameEMG frameEMG1, frameEMG2;
    
    // Output matrices hold numeric data
    mxArray *outData1[NUM_FIELDS];
    mxArray *outData2[NUM_FIELDS];
    
    // Compute size of output matrices
    szIMU1 = READABLE_COUNT(collector.getCountIMU(1));
    if (countMyos<2) {
      szEMG1 = READABLE_COUNT(collector.getCountEMG(1));
    } else {
      szIMU2 = READABLE_COUNT(collector.getCountIMU(2));
    }

    // Initialize output matrices
    makeOutputIMU(outData1,szIMU1);
    makeOutputEMG(outData1,szEMG1);
    makeOutputIMU(outData2,szIMU2);
    makeOutputEMG(outData2,szEMG2);

    // Iteratively drain the queue while filling outDataN matrices
    while (iiIMU1<szIMU1) { // Read from Myo 1 IMU
      frameIMU1 = collector.getFrameIMU(1);
      fillOutputIMU(outData1,frameIMU1,iiIMU1,szIMU1);
      iiIMU1++;
    }
    while (iiEMG1<szEMG1) { // Read from Myo 1 EMG
      frameEMG1 = collector.getFrameEMG(1);
      fillOutputEMG(outData1,frameEMG1,iiEMG1,szEMG1);
      iiEMG1++;
    }
    while (iiIMU2<szIMU2) { // Read from Myo 2 IMU
      frameIMU2 = collector.getFrameIMU(2);
      fillOutputIMU(outData2,frameIMU2,iiIMU2,szIMU2);
      iiIMU2++;
    }
    while (iiEMG2<szEMG2) { // Read from Myo 2 EMG
      frameEMG2 = collector.getFrameEMG(2);
      fillOutputEMG(outData2,frameEMG2,iiEMG2,szEMG2);
      iiEMG2++;
    }
    // END CRITICAL SECTION - release lock
    if ( !ReleaseMutex(hMutex))
      mexErrMsgTxt("Failed to release lock\n");
    
    // Assign outDataN matrices to MATLAB struct matrix
    plhs[DATA_STRUCT_OUT_NUM] = mxCreateStructMatrix(1,countMyos,NUM_FIELDS,output_fields);
    assnOutputStruct(plhs[DATA_STRUCT_OUT_NUM], outData1, 1);
    if (countMyos>1) {
      assnOutputStruct(plhs[DATA_STRUCT_OUT_NUM], outData2, 2);
    }
    
  } else if ( !strcmp("stop_streaming",cmd) ) {
    // ----------------------------------------- myo_mex stop_streaming ---
    if ( !mexIsLocked() )
      mexErrMsgTxt("myo_mex is not initialized.\n");
    if ( !runThreadFlag )
      mexErrMsgTxt("myo_mex is not streaming.\n");
    if ( nlhs>0 )
      mexErrMsgTxt("myo_mex too many outputs specified.\n");
    
    // Terminate thread and reset state
    runThreadFlag = false; // thread sees this flag and exits
    WaitForSingleObject( hThread, INFINITE );
    CloseHandle( hThread );
    hThread = NULL;
    
    // Terminate data logging and reset state
    collector.addDataEnabled = false; // stop handling data events
    collector.syncDataSources(); // sync data up again (flushes queue)
    
  } else if ( !strcmp("delete",cmd) ) {
    // ----------------------------------------- myo_mex delete -----------
    
    if ( !mexIsLocked() )
      mexErrMsgTxt("myo_mex is not initialized.\n");
    if ( runThreadFlag )
      mexErrMsgTxt("myo_mex cannot be deleted while streaming. Call stop_streaming first.\n");
    if ( nlhs>0 )
      mexErrMsgTxt("myo_mex too many outputs specified.\n");
    
    CloseHandle (hMutex);
    hMutex = NULL;
    mexUnlock();
    if (pHub!=NULL)
      delete pHub;
    pHub = NULL; // forget the deleted Hub, its Myo and their MyoData so a
    pMyo = NULL; // later init in this session starts clean
    collector.reset();
    
  } else {
    mexErrMsgTxt("unknown command!\n");
  }
  
  return;
}



