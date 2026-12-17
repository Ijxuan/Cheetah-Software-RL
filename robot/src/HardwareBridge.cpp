/*!
 * @file HardwareBridge.cpp
 * @brief Interface between robot code and robot hardware
 *
 * This class initializes the hardware of both robots and allows the robot
 * controller to access it
 */
#ifdef linux 

#include <sys/mman.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>
#include <thread>
#include "Configuration.h"
#include "RapidRLBuildConfig.h"

#include "HardwareBridge.h"
#include "rt/rt_rc_interface.h"
#include "rt/rt_sbus.h"
#include "rt/rt_spi.h"
#include "rt/rt_vectornav.h"
#include "rt/rt_ethercat.h"
#include "Utilities/Utilities_print.h"
#include <chrono>

#define USE_MICROSTRAIN

/*!
 * If an error occurs during initialization, before motors are enabled, print
 * error and exit.
 * @param reason Error message string
 * @param printErrno If true, also print C errno
 */
void HardwareBridge::initError(const char* reason, bool printErrno) {
  printf("FAILED TO INITIALIZE HARDWARE: %s\n", reason);

  if (printErrno) {
    printf("Error: %s\n", strerror(errno));
  }

  exit(-1);
}

/*!
 * All hardware initialization steps that are common between Cheetah 3 and Mini Cheetah
 */
void HardwareBridge::initCommon() {
  printf("[HardwareBridge] Init stack\n");
  prefaultStack();
  printf("[HardwareBridge] Init scheduler\n");
  setupScheduler();
  if (!_interfaceLCM.good()) {
    initError("_interfaceLCM failed to initialize\n", false);
  }

  printf("[HardwareBridge] Subscribe LCM\n");
  _interfaceLCM.subscribe("interface", &HardwareBridge::handleGamepadLCM, this);
  _interfaceLCM.subscribe("interface_request", &HardwareBridge::handleControlParameter, this);
  _interfaceLCM.subscribe("cmd_vel", &HardwareBridge::handleCmdVelLCM, this);
  _interfaceLCM.subscribe("cmd_vel_msg", &HardwareBridge::handleCmdVelLCM, this);
  _interfaceLCM.subscribe("CMD_VEL_LCM", &HardwareBridge::handleCmdVelLCM, this);
  printf("[HardwareBridge] cmd_vel_msg subscribe success: channels cmd_vel, cmd_vel_msg, CMD_VEL_LCM\n");
  _interfaceLCM.subscribe("STAIR_STATE_LCM", &HardwareBridge::handleStairStateLCM, this);
  printf("[HardwareBridge] stair_state_msg subscribe success: channel STAIR_STATE_LCM; "
         "NAVIGATION_CONTROLLER_SWITCH_ENABLED=%d\n", NAVIGATION_CONTROLLER_SWITCH_ENABLED);
  //_interfaceLCM.subscribe ("t265_position_msg", &HardwareBridge::handleT265LCM , this );


// _key_lcm.subscribe("KEYBOARD", &HardwareBridge::handleMessage,this);
// _interfaceLCM.subscribe("KEYBOARD", &HardwareBridge::handleMessage,this);

  printf("[HardwareBridge] Start interface LCM handler\n");
  _interfaceLcmThread = std::thread(&HardwareBridge::handleInterfaceLCM, this);
}

/*!
 * Run interface LCM
 */
void HardwareBridge::handleInterfaceLCM() {
  while (!_interfaceLcmQuit) _interfaceLCM.handle();
}

/*!
 * Writes to a 16 KB buffer on the stack. If we are using 4K pages for our
 * stack, this will make sure that we won't have a page fault when the stack
 * grows.  Also mlock's all pages associated with the current process, which
 * prevents the cheetah software from being swapped out.  If we do run out of
 * memory, the robot program will be killed by the OOM process killer (and
 * leaves a log) instead of just becoming unresponsive.
 */
void HardwareBridge::prefaultStack() {
  printf("[Init] Prefault stack...\n");
  volatile char stack[MAX_STACK_SIZE];
  memset(const_cast<char*>(stack), 0, MAX_STACK_SIZE);
  if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
    initError(
        "mlockall failed.  This is likely because you didn't run robot as "
        "root.\n",
        true);
  }
}

/*!
 * Configures the scheduler for real time priority
 */
void HardwareBridge::setupScheduler() {
  printf("[Init] Setup RT Scheduler...\n");
  struct sched_param params;
  params.sched_priority = TASK_PRIORITY;
  if (sched_setscheduler(0, SCHED_FIFO, &params) == -1) {
    initError("sched_setscheduler failed.\n", true);
  }
}

/*!
 * LCM Handler for gamepad message
 */
void HardwareBridge::handleGamepadLCM(const lcm::ReceiveBuffer* rbuf,
                                      const std::string& chan,
                                      const gamepad_lcmt* msg) {
  (void)rbuf;
  _gamepadCommand.set(msg);
  printf("[HardwareBridge] gamepad on %s: left=(%.3f, %.3f), right=(%.3f, %.3f)\n",
         chan.c_str(),
         msg->leftStickAnalog[0],
         msg->leftStickAnalog[1],
         msg->rightStickAnalog[0],
         msg->rightStickAnalog[1]);
}

void HardwareBridge::handleCmdVelLCM(const lcm::ReceiveBuffer* rbuf,
                                     const std::string& chan,
                                     const cmd_vel_msg* msg) {
  (void)rbuf;
  (void)chan;
  set_cmd_vel_command(msg->vx, msg->wz);
  
  // printf("[HardwareBridge] cmd_vel_msg received on %s: vx=%.3f, wz=%.3f\n",
  //        chan.c_str(), msg->vx, msg->wz);
}

void HardwareBridge::handleStairStateLCM(const lcm::ReceiveBuffer* rbuf,
                                        const std::string& chan,
                                        const stair_state_msg* msg) {
  (void)rbuf;
  const char* requestedGait = "无效步态";
  switch (msg->gait) {
    case 0: requestedGait = "平地"; break;
    case 1: requestedGait = "上楼梯"; break;
    case 2: requestedGait = "下楼梯"; break;
  }
  NavigationGaitDiagnostics diagnostics;
  const auto result = set_navigation_gait_command(msg->gait, &diagnostics);
  // Log accepted transitions only; repeated packets and rejected/no-op
  // requests must not flood the terminal. Actual completion is logged by FSM.
  if (result != NavigationGaitResult::Requested) return;
  const char* action = "无效步态，忽略";
  switch (result) {
    case NavigationGaitResult::Invalid: break;
    case NavigationGaitResult::NotInRL: action = "未处于RL模式，忽略"; break;
    case NavigationGaitResult::NavigationInactive: action = "导航未启用或已超时，忽略"; break;
    case NavigationGaitResult::AlreadyRequested: action = "目标已请求，无需重复请求"; break;
    case NavigationGaitResult::PrintOnly: action = "仅打印：满足请求条件，未提交切换"; break;
    case NavigationGaitResult::Requested: action = "已提交切换请求，等待现有交接流程"; break;
    case NavigationGaitResult::Confirming: action = "拒绝切换：连续确认不足5次"; break;
    case NavigationGaitResult::CoolingDown: action = "拒绝切换：交接后冷却未满2秒"; break;
    case NavigationGaitResult::Switching: action = "拒绝切换：控制器正在交接，不缓存请求"; break;
  }
  const char* target = msg->gait == 0 ? "平地(54)" :
                       (msg->gait == 1 || msg->gait == 2 ? "楼梯(53)" : "无效");
  printf("[Navigation] channel=%s 请求步态=%s gait=%d state=%d is_stairs=%d "
         "distance=%.3f m slope=%.6f target=%s switch_enabled=%d "
         "confirm=%d/5 cooldown_remaining=%.3f s action=%s\n",
         chan.c_str(), requestedGait, static_cast<int>(msg->gait),
         static_cast<int>(msg->state), static_cast<int>(msg->is_stairs),
         msg->distance, msg->slope, target, NAVIGATION_CONTROLLER_SWITCH_ENABLED,
         diagnostics.confirmations, diagnostics.cooldown_remaining, action);
}

/*!
 * LCM Handler for control parameters
 */
void HardwareBridge::handleControlParameter(
    const lcm::ReceiveBuffer* rbuf, const std::string& chan,
    const control_parameter_request_lcmt* msg) {
  (void)rbuf;
  (void)chan;
  if (msg->requestNumber <= _parameter_response_lcmt.requestNumber) {
    // nothing to do!
    printf(
        "[HardwareBridge] Warning: the interface has run a ControlParameter "
        "iteration, but there is no new request!\n");
    // return;
  }

  // sanity check
  s64 nRequests = msg->requestNumber - _parameter_response_lcmt.requestNumber;
  if (nRequests != 1) {
    printf("[ERROR] Hardware bridge: we've missed %ld requests\n",
           nRequests - 1);
  }

  switch (msg->requestKind) {
    case (s8)ControlParameterRequestKind::SET_USER_PARAM_BY_NAME: {
      if(!_userControlParameters) {
        printf("[Warning] Got user param %s, but not using user parameters!\n",
               (char*)msg->name);
      } else {
        std::string name((char*)msg->name);
        ControlParameter& param = _userControlParameters->collection.lookup(name);

        // type check
        if ((s8)param._kind != msg->parameterKind) {
          throw std::runtime_error(
              "type mismatch for parameter " + name + ", robot thinks it is " +
              controlParameterValueKindToString(param._kind) +
              " but received a command to set it to " +
              controlParameterValueKindToString(
                  (ControlParameterValueKind)msg->parameterKind));
        }

        // do the actual set
        ControlParameterValue v;
        memcpy(&v, msg->value, sizeof(v));
        param.set(v, (ControlParameterValueKind)msg->parameterKind);

        // respond:
        _parameter_response_lcmt.requestNumber =
            msg->requestNumber;  // acknowledge that the set has happened
        _parameter_response_lcmt.parameterKind =
            msg->parameterKind;  // just for debugging print statements
        memcpy(_parameter_response_lcmt.value, msg->value, 64);
        //_parameter_response_lcmt.value = _parameter_request_lcmt.value; // just
        //for debugging print statements
        strcpy((char*)_parameter_response_lcmt.name,
               name.c_str());  // just for debugging print statements
        _parameter_response_lcmt.requestKind = msg->requestKind;

        printf("[User Control Parameter] set %s to %s\n", name.c_str(),
               controlParameterValueToString(
                   v, (ControlParameterValueKind)msg->parameterKind)
                   .c_str());
      }
    } break;

    case (s8)ControlParameterRequestKind::SET_ROBOT_PARAM_BY_NAME: {
      std::string name((char*)msg->name);
      ControlParameter& param = _robotParams.collection.lookup(name);

      // type check
      if ((s8)param._kind != msg->parameterKind) {
        throw std::runtime_error(
            "type mismatch for parameter " + name + ", robot thinks it is " +
            controlParameterValueKindToString(param._kind) +
            " but received a command to set it to " +
            controlParameterValueKindToString(
                (ControlParameterValueKind)msg->parameterKind));
      }

      // do the actual set
      ControlParameterValue v;
      memcpy(&v, msg->value, sizeof(v));
      param.set(v, (ControlParameterValueKind)msg->parameterKind);

      // respond:
      _parameter_response_lcmt.requestNumber =
          msg->requestNumber;  // acknowledge that the set has happened
      _parameter_response_lcmt.parameterKind =
          msg->parameterKind;  // just for debugging print statements
      memcpy(_parameter_response_lcmt.value, msg->value, 64);
      //_parameter_response_lcmt.value = _parameter_request_lcmt.value; // just
      //for debugging print statements
      strcpy((char*)_parameter_response_lcmt.name,
             name.c_str());  // just for debugging print statements
      _parameter_response_lcmt.requestKind = msg->requestKind;

      printf("[Robot Control Parameter] set %s to %s\n", name.c_str(),
             controlParameterValueToString(
                 v, (ControlParameterValueKind)msg->parameterKind)
                 .c_str());

    } break;

    default: {
      throw std::runtime_error("parameter type unsupported");
    }
    break;
  }
  _interfaceLCM.publish("interface_response", &_parameter_response_lcmt);
}


MiniCheetahHardwareBridge::MiniCheetahHardwareBridge(RobotController* robot_ctrl, bool load_parameters_from_file)
    : HardwareBridge(robot_ctrl), _spiLcm(getLcmUrl(255)), _microstrainLcm(getLcmUrl(255)) {
  _load_parameters_from_file = load_parameters_from_file;
}

/*!
 * Main method for Mini Cheetah hardware
 */
void MiniCheetahHardwareBridge::run() {
  initCommon();
  initHardware();

  if(_load_parameters_from_file) {
    printf("[Hardware Bridge] Loading parameters from file...\n");

    try {
      _robotParams.initializeFromYamlFile(THIS_COM "config/mini-cheetah-defaults.yaml");
    } catch(std::exception& e) {
      printf("Failed to initialize robot parameters from yaml file: %s\n", e.what());
      exit(1);
    }

    if(!_robotParams.isFullyInitialized()) {
      printf("Failed to initialize all robot parameters\n");
      exit(1);
    }

    printf("Loaded robot parameters\n");

    if(_userControlParameters) {
      try {
        _userControlParameters->initializeFromYamlFile(THIS_COM "config/mc-mit-ctrl-user-parameters.yaml");
      } catch(std::exception& e) {
        printf("Failed to initialize user parameters from yaml file: %s\n", e.what());
        exit(1);
      }

      if(!_userControlParameters->isFullyInitialized()) {
        printf("Failed to initialize all user parameters\n");
        exit(1);
      }

      printf("Loaded user parameters\n");
    } else {
      printf("Did not load user parameters because there aren't any\n");
    }
  } else {
    printf("[Hardware Bridge] Loading parameters over LCM...\n");
    while (!_robotParams.isFullyInitialized()) {
      printf("[Hardware Bridge] Waiting for robot parameters...\n");
      usleep(1000000);
    }

    if(_userControlParameters) {
      while (!_userControlParameters->isFullyInitialized()) {
        printf("[Hardware Bridge] Waiting for user parameters...\n");
        usleep(1000000);
      }
    }
  }



  printf("[Hardware Bridge] Got all parameters, starting up!\n");

  _robotRunner =
      new RobotRunner(_controller, &taskManager, _robotParams.controller_dt, "robot-control");

  _robotRunner->driverCommand = &_gamepadCommand;
  _robotRunner->spiData = &_spiData;
  _robotRunner->spiCommand = &_spiCommand;
  _robotRunner->robotType = RobotType::MINI_CHEETAH;
  _robotRunner->vectorNavData = &_vectorNavData;
  _robotRunner->controlParameters = &_robotParams;
  _robotRunner->visualizationData = &_visualizationData;
  _robotRunner->cheetahMainVisualization = &_mainCheetahVisualization;

  // Ensure deterministic startup command state before EtherCAT task starts.
  // Otherwise early runSpi() cycles may read uninitialized _spiCommand flags.
  memset(&_spiCommand, 0, sizeof(_spiCommand));
  memset(&_spiData, 0, sizeof(_spiData));

  _firstRun = false;

  // init control thread

  statusTask.start();

  // spi Task start
  // PeriodicMemberFunction<MiniCheetahHardwareBridge> spiTask(
  //     &taskManager, .002, "spi", &MiniCheetahHardwareBridge::runSpi, this);
  // spiTask.start();

  // EtherCAT task (1 ms period). Configure this thread explicitly instead of
  // relying on the process-wide scheduler inherited by every worker thread.
  PeriodicMemberFunction<MiniCheetahHardwareBridge> ecatTask(
      &taskManager, .001, "ecat-mini", &MiniCheetahHardwareBridge::runSpi, this);
  ecatTask.setThreadCpuAffinity(rapid_rl::build_config::kEthercatCpuCore);
  ecatTask.setThreadRealtimePriority(
      rapid_rl::build_config::kEthercatRtPriority);
  ecatTask.start();

  PeriodicMemberFunction<MiniCheetahHardwareBridge> motorFeedbackTask(
      &taskManager, .002, "motor-feedback",
      &MiniCheetahHardwareBridge::publishMotorFeedback, this);
  motorFeedbackTask.start();

  // microstrain
  if(_microstrainInit)
    _microstrainThread = std::thread(&MiniCheetahHardwareBridge::runMicrostrain, this);

  // robot controller start
  _robotRunner->start();

  // visualization start
  PeriodicMemberFunction<MiniCheetahHardwareBridge> visualizationLCMTask(
      &taskManager, .0167, "lcm-vis",
      &MiniCheetahHardwareBridge::publishVisualizationLCM, this);
  visualizationLCMTask.start();

  _port = init_js();
  PeriodicMemberFunction<HardwareBridge> sbusTask(
      &taskManager, .005, "rc_controller", &HardwareBridge::run_sbus, this);
  sbusTask.start();

  // temporary hack: microstrain logger
  PeriodicMemberFunction<MiniCheetahHardwareBridge> microstrainLogger(
      &taskManager, .001, "microstrain-logger", &MiniCheetahHardwareBridge::logMicrostrain, this);
  microstrainLogger.start();

  for (;;) {
    usleep(1000000);
    // printf("joy %f\n", _robotRunner->driverCommand->leftStickAnalog[0]);
  }
}

/*!
 * Receive RC with SBUS
 */
// int first_time_run=1;
// int run_times=0;
void HardwareBridge::run_sbus()
 {
//rlh 2023.6.10
  if (_port > 0) js_complete(_port);
}



void MiniCheetahHardwareBridge::runMicrostrain() {
  while(true) {
    _microstrainImu.run();

#ifdef USE_MICROSTRAIN
    _vectorNavData.accelerometer = _microstrainImu.acc;
    _vectorNavData.quat[0] = _microstrainImu.quat[1];
    _vectorNavData.quat[1] = _microstrainImu.quat[2];
    _vectorNavData.quat[2] = _microstrainImu.quat[3];
    _vectorNavData.quat[3] = _microstrainImu.quat[0];
    _vectorNavData.gyro = _microstrainImu.gyro;
#endif
  }


}

void MiniCheetahHardwareBridge::logMicrostrain() {
  _microstrainImu.updateLCM(&_microstrainData);
  _microstrainLcm.publish("microstrain", &_microstrainData);
}

/*!
 * Initialize Mini Cheetah specific hardware
 */
void MiniCheetahHardwareBridge::initHardware() {
  _vectorNavData.quat << 1, 0, 0, 0;
#ifndef USE_MICROSTRAIN
  printf("[MiniCheetahHardware] Init vectornav\n");
  if (!init_vectornav(&_vectorNavData)) {
    printf("Vectornav failed to initialize\n");
    //initError("failed to initialize vectornav!\n", false);
  }
#endif

  // init_spi();
  // Use the default adapter configured in rt_ethercat.cpp so NIC name is
  // maintained in a single place.
  rt_ethercat_init();

  _microstrainInit = _microstrainImu.tryInit(0, 460800);//921600); // lord设置921600,        ttyUSB0

}

void Cheetah3HardwareBridge::initHardware() {
  _vectorNavData.quat << 1, 0, 0, 0;
  printf("[Cheetah 3 Hardware] Init vectornav\n");
  if (!init_vectornav(&_vectorNavData)) {
    printf("Vectornav failed to initialize\n");
    printf_color(PrintColor::Red, "****************\n"
                                  "**  WARNING!  **\n"
                                  "****************\n"
                                  "  IMU DISABLED  \n"
                                  "****************\n\n");
    //initError("failed to initialize vectornav!\n", false);
  }
}

/*!
 * Run Mini Cheetah SPI
 */
void MiniCheetahHardwareBridge::runSpi() {
  // spi_command_t* cmd = get_spi_command();
  // spi_data_t* data = get_spi_data();
  //
  // memcpy(cmd, &_spiCommand, sizeof(spi_command_t));
  // spi_driver_run();
  // memcpy(&_spiData, data, sizeof(spi_data_t));
  //
  // _spiLcm.publish("spi_data", data);
  // _spiLcm.publish("spi_command", cmd);

  // Snapshot command once per cycle to avoid mixed-frame reads while RobotRunner
  // updates _spiCommand concurrently in another thread.
  const auto spi_cmd_snapshot = _spiCommand;

  for (int leg = 0; leg < 4; leg++) {
    for (int axis = 0; axis < 3; axis++) {
      _tiBoardCommand[leg].position_des[axis] = 0.f;
      _tiBoardCommand[leg].velocity_des[axis] = 0.f;
      _tiBoardCommand[leg].kp[axis] = 0.f;
      _tiBoardCommand[leg].kd[axis] = 0.f;
      _tiBoardCommand[leg].force_ff[axis] = 0.f;
      _tiBoardCommand[leg].zero_offset[axis] = 0.f;
    }

    _tiBoardCommand[leg].q_des[0] = spi_cmd_snapshot.q_des_abad[leg];
    _tiBoardCommand[leg].q_des[1] = spi_cmd_snapshot.q_des_hip[leg];
    _tiBoardCommand[leg].q_des[2] = spi_cmd_snapshot.q_des_knee[leg];
    _tiBoardCommand[leg].qd_des[0] = spi_cmd_snapshot.qd_des_abad[leg];
    _tiBoardCommand[leg].qd_des[1] = spi_cmd_snapshot.qd_des_hip[leg];
    _tiBoardCommand[leg].qd_des[2] = spi_cmd_snapshot.qd_des_knee[leg];
    _tiBoardCommand[leg].kp_joint[0] = spi_cmd_snapshot.kp_abad[leg];
    _tiBoardCommand[leg].kp_joint[1] = spi_cmd_snapshot.kp_hip[leg];
    _tiBoardCommand[leg].kp_joint[2] = spi_cmd_snapshot.kp_knee[leg];
    _tiBoardCommand[leg].kd_joint[0] = spi_cmd_snapshot.kd_abad[leg];
    _tiBoardCommand[leg].kd_joint[1] = spi_cmd_snapshot.kd_hip[leg];
    _tiBoardCommand[leg].kd_joint[2] = spi_cmd_snapshot.kd_knee[leg];
    _tiBoardCommand[leg].tau_ff[0] = spi_cmd_snapshot.tau_abad_ff[leg];
    _tiBoardCommand[leg].tau_ff[1] = spi_cmd_snapshot.tau_hip_ff[leg];
    _tiBoardCommand[leg].tau_ff[2] = spi_cmd_snapshot.tau_knee_ff[leg];
    _tiBoardCommand[leg].enable = (spi_cmd_snapshot.flags[leg] != 0) ? 1 : 0;
    _tiBoardCommand[leg].zero = 0;
    _tiBoardCommand[leg].max_torque = 208.5f;
  }

  rt_ethercat_set_command(_tiBoardCommand);
  rt_ethercat_run(&_motorFeedback);
  rt_ethercat_get_data(_tiBoardData, &_motorFeedback);

  for (int leg = 0; leg < 4; leg++) {
    _spiData.q_abad[leg] = _tiBoardData[leg].q[0];
    _spiData.q_hip[leg] = _tiBoardData[leg].q[1];
    _spiData.q_knee[leg] = _tiBoardData[leg].q[2];
    _spiData.qd_abad[leg] = _tiBoardData[leg].dq[0];
    _spiData.qd_hip[leg] = _tiBoardData[leg].dq[1];
    _spiData.qd_knee[leg] = _tiBoardData[leg].dq[2];
    _spiData.flags[leg] = _tiBoardData[leg].loop_count_ti;
  }

  _motorFeedbackQueue.push(_motorFeedback.withCommands(_tiBoardCommand));

  // SPI LCM message types are spi_data_t/spi_command_t.
  // Keep these channels disabled during EtherCAT transition.
  // _spiLcm.publish("spi_data", &_spiData);
  // _spiLcm.publish("spi_command", &_spiCommand);
}

void MiniCheetahHardwareBridge::publishMotorFeedback() {
  MotorFeedbackSample sample;
  int count = 0;
  // Bound work per wake when the consumer is catching up.
  for (; count < 32 && _motorFeedbackQueue.pop(sample); ++count) {
    _spiLcm.publish(kMotorFeedbackChannel, &sample.message);
  }
#if ECAT_ENABLE_MOTOR_FEEDBACK_LOG
  // Print the last sample in this batch, outside the EtherCAT task and its lock.
  if (count > 0) {
    const auto table = _motorFeedbackDisplay.formatIfDue(
        sample, MotorFeedbackDisplay::Clock::now());
    if (!table.empty()) {
      std::fputs(table.c_str(), stdout);
    }
  }
#endif
}

void Cheetah3HardwareBridge::runEcat() {
  rt_ethercat_set_command(_tiBoardCommand);
  rt_ethercat_run();
  rt_ethercat_get_data(_tiBoardData);

  publishEcatLCM();
}

void Cheetah3HardwareBridge::publishEcatLCM() {
  for(int leg = 0; leg < 4; leg++) {
    ecatCmdLcm.x_des[leg] = _tiBoardCommand[leg].position_des[0];
    ecatCmdLcm.y_des[leg] = _tiBoardCommand[leg].position_des[1];
    ecatCmdLcm.z_des[leg] = _tiBoardCommand[leg].position_des[2];
    ecatCmdLcm.dx_des[leg] = _tiBoardCommand[leg].velocity_des[0];
    ecatCmdLcm.dy_des[leg] = _tiBoardCommand[leg].velocity_des[1];
    ecatCmdLcm.dz_des[leg] = _tiBoardCommand[leg].velocity_des[2];
    ecatCmdLcm.kpx[leg] = _tiBoardCommand[leg].kp[0];
    ecatCmdLcm.kpy[leg] = _tiBoardCommand[leg].kp[1];
    ecatCmdLcm.kpz[leg] = _tiBoardCommand[leg].kp[2];
    ecatCmdLcm.kdx[leg] = _tiBoardCommand[leg].kd[0];
    ecatCmdLcm.kdy[leg] = _tiBoardCommand[leg].kd[1];
    ecatCmdLcm.kdz[leg] = _tiBoardCommand[leg].kd[2];
    ecatCmdLcm.enable[leg] = _tiBoardCommand[leg].enable;
    ecatCmdLcm.zero_joints[leg] = _tiBoardCommand[leg].zero;
    ecatCmdLcm.fx_ff[leg] = _tiBoardCommand[leg].force_ff[0];
    ecatCmdLcm.fy_ff[leg] = _tiBoardCommand[leg].force_ff[1];
    ecatCmdLcm.fz_ff[leg] = _tiBoardCommand[leg].force_ff[2];
    ecatCmdLcm.tau_abad_ff[leg] = _tiBoardCommand[leg].tau_ff[0];
    ecatCmdLcm.tau_hip_ff[leg] = _tiBoardCommand[leg].tau_ff[1];
    ecatCmdLcm.tau_knee_ff[leg] = _tiBoardCommand[leg].tau_ff[2];
    ecatCmdLcm.q_des_abad[leg] = _tiBoardCommand[leg].q_des[0];
    ecatCmdLcm.q_des_hip[leg] = _tiBoardCommand[leg].q_des[1];
    ecatCmdLcm.q_des_knee[leg] = _tiBoardCommand[leg].q_des[2];
    ecatCmdLcm.qd_des_abad[leg] = _tiBoardCommand[leg].qd_des[0];
    ecatCmdLcm.qd_des_hip[leg] = _tiBoardCommand[leg].qd_des[1];
    ecatCmdLcm.qd_des_knee[leg] = _tiBoardCommand[leg].qd_des[2];
    ecatCmdLcm.kp_joint_abad[leg] = _tiBoardCommand[leg].kp_joint[0];
    ecatCmdLcm.kp_joint_hip[leg] = _tiBoardCommand[leg].kp_joint[1];
    ecatCmdLcm.kp_joint_knee[leg] = _tiBoardCommand[leg].kp_joint[2];
    ecatCmdLcm.kd_joint_abad[leg] = _tiBoardCommand[leg].kd_joint[0];
    ecatCmdLcm.kd_joint_hip[leg] = _tiBoardCommand[leg].kd_joint[1];
    ecatCmdLcm.kd_joint_knee[leg] = _tiBoardCommand[leg].kd_joint[2];
    ecatCmdLcm.max_torque[leg] = _tiBoardCommand[leg].max_torque;
  }

  for(int leg = 0; leg < 4; leg++) {
    ecatDataLcm.x[leg] = _tiBoardData[leg].position[0];
    ecatDataLcm.y[leg] = _tiBoardData[leg].position[1];
    ecatDataLcm.z[leg] = _tiBoardData[leg].position[2];
    ecatDataLcm.dx[leg] = _tiBoardData[leg].velocity[0];
    ecatDataLcm.dy[leg] = _tiBoardData[leg].velocity[1];
    ecatDataLcm.dz[leg] = _tiBoardData[leg].velocity[2];
    ecatDataLcm.fx[leg] = _tiBoardData[leg].force[0];
    ecatDataLcm.fy[leg] = _tiBoardData[leg].force[1];
    ecatDataLcm.fz[leg] = _tiBoardData[leg].force[2];
    ecatDataLcm.q_abad[leg] = _tiBoardData[leg].q[0];
    ecatDataLcm.q_hip[leg] = _tiBoardData[leg].q[1];
    ecatDataLcm.q_knee[leg] = _tiBoardData[leg].q[2];
    ecatDataLcm.dq_abad[leg] = _tiBoardData[leg].dq[0];
    ecatDataLcm.dq_hip[leg] = _tiBoardData[leg].dq[1];
    ecatDataLcm.dq_knee[leg] = _tiBoardData[leg].dq[2];
    ecatDataLcm.tau_abad[leg] = _tiBoardData[leg].tau[0];
    ecatDataLcm.tau_hip[leg] = _tiBoardData[leg].tau[1];
    ecatDataLcm.tau_knee[leg] = _tiBoardData[leg].tau[2];
    ecatDataLcm.tau_des_abad[leg] = _tiBoardData[leg].tau_des[0];
    ecatDataLcm.tau_des_hip[leg] = _tiBoardData[leg].tau_des[1];
    ecatDataLcm.tau_des_knee[leg] = _tiBoardData[leg].tau_des[2];
    ecatDataLcm.loop_count_ti[leg] = _tiBoardData[leg].loop_count_ti;
    ecatDataLcm.ethercat_count_ti[leg] = _tiBoardData[leg].ethercat_count_ti;
    ecatDataLcm.microtime_ti[leg] = _tiBoardData[leg].microtime_ti;
  }

  _ecatLCM.publish("ecat_cmd", &ecatCmdLcm);
  _ecatLCM.publish("ecat_data", &ecatDataLcm);
}

/*!
 * Send LCM visualization data
 */
void HardwareBridge::publishVisualizationLCM() {
  cheetah_visualization_lcmt visualization_data;
  for (int i = 0; i < 3; i++) {
    visualization_data.x[i] = _mainCheetahVisualization.p[i];
  }

  for (int i = 0; i < 4; i++) {
    visualization_data.quat[i] = _mainCheetahVisualization.quat[i];
    visualization_data.rgba[i] = _mainCheetahVisualization.color[i];
  }

  for (int i = 0; i < 12; i++) {
    visualization_data.q[i] = _mainCheetahVisualization.q[i];
  }

  _visualizationLCM.publish("main_cheetah_visualization", &visualization_data);
}

Cheetah3HardwareBridge::Cheetah3HardwareBridge(RobotController *rc) : HardwareBridge(rc),  _ecatLCM(getLcmUrl(255)) {

}

void Cheetah3HardwareBridge::run() {
  initCommon();
  initHardware();

  printf("[Hardware Bridge] Loading parameters over LCM...\n");
  while (!_robotParams.isFullyInitialized()) {
    printf("[Hardware Bridge] Waiting for robot parameters...\n");
    usleep(1000000);
  }

  if(_userControlParameters) {
    while (!_userControlParameters->isFullyInitialized()) {
      printf("[Hardware Bridge] Waiting for user parameters...\n");
      usleep(1000000);
    }
  }

  printf("[Hardware Bridge] Got all parameters, starting up!\n");

  _robotRunner =
      new RobotRunner(_controller, &taskManager, _robotParams.controller_dt, "robot-control");

  _robotRunner->driverCommand = &_gamepadCommand;
  _robotRunner->tiBoardData = _tiBoardData;
  _robotRunner->tiBoardCommand = _tiBoardCommand;
  _robotRunner->robotType = RobotType::CHEETAH_3;
  _robotRunner->controlParameters = &_robotParams;
  _robotRunner->visualizationData = &_visualizationData;
  _robotRunner->cheetahMainVisualization = &_mainCheetahVisualization;
  _robotRunner->vectorNavData = &_vectorNavData;

  _robotRunner->init();
  _firstRun = false;

  // init control thread

  statusTask.start();

  rt_ethercat_init();
  // Ecat Task start
  PeriodicMemberFunction<Cheetah3HardwareBridge> ecatTask(
      &taskManager, .001, "ecat", &Cheetah3HardwareBridge::runEcat, this);
  ecatTask.start();

  // robot controller start
  _robotRunner->start();

  // visualization start
  PeriodicMemberFunction<Cheetah3HardwareBridge> visualizationLCMTask(
      &taskManager, .0167, "lcm-vis",
      &MiniCheetahHardwareBridge::publishVisualizationLCM, this);
  visualizationLCMTask.start();

  // rc controller disabled for now
  //sbus remoter
  _port = init_sbus(false);  // Not Simulation
  PeriodicMemberFunction<HardwareBridge> sbusTask(
      &taskManager, .005, "rc_controller", &HardwareBridge::run_sbus, this);
  sbusTask.start();


  for (;;) {
    usleep(100000);
    taskManager.printStatus();
    // printf("joy %f\n", _robotRunner->driverCommand->leftStickAnalog[0]);
  }
}

#endif
