#ifndef ENCODER_TXS_DEVICE_H
#define ENCODER_TXS_DEVICE_H
#include "systemConfig.h"
#include "Libs/QuadratureEncoder.h"
#include "Libs/MultiAxisStep.h"
#include "Libs/IrqGuard.h"
#include <atomic>
struct AxisCommand {
  uint32_t pulses=MOTOR_DEFAULT_PULSES, hz=MOTOR_DEFAULT_HZ;
  bool forward=true;
  uint32_t homeBudget=0;
  bool homeForward=false;
};
struct Device {
  QuadratureEncoder *encoder[3]{};
  MultiAxisStep *motor=nullptr;
  UART_HandleTypeDef *uart=nullptr;
  std::atomic<bool> encoderReady{false};
  volatile bool motorReady=false;
  volatile uint32_t stopEpoch=0;
  uint32_t commandEpoch=0;
  uint8_t selected=1; // Mask 1/2/4 or 7 (all).
  AxisCommand command[3]{};
  bool zeroPending[3]{};
  bool streamEnabled=false;
  uint32_t lastPrint_ms=0, lastReport_ms[3]{};
  uint32_t lastReportOrigin[3]{};
  int32_t lastReport_count[3]{};
};
inline Device dev{};
bool XX_initEncoder();
void XX_serviceEncoder();
bool XX_encodersAvailable(uint8_t mask);
void XX_zeroSelected();
void XX_reportEncoderDiagnostics();
bool XX_initMotor();
void XX_armSelected();
void XX_moveMotor();
void XX_serviceMotor();
void XX_reportMotor();
void XX_stopMotorISR(bool disableDrivers=false);
void XX_initHome();
void XX_homeInputTickISR();
void XX_reportHomeInputs(uint8_t mask=7U);
void XX_toggleHomeWatch();
void XX_teachHomeInput(uint8_t mask,uint32_t step);
bool XX_homeBusy();
void XX_startHome(uint8_t mask);
void XX_serviceHome();
void XX_homeTickISR(int32_t counts[3]);
void XX_invalidateHome(uint8_t mask);
void XX_homeLatchTable(uint8_t mask,const int32_t counts[3]);
void XX_homeForgetTable(uint8_t mask);
void XX_reportHome();
bool XX_homeReferences(int32_t edges[3]);
bool XX_startWorkSteps(uint8_t mask,const StepJob jobs[3]);
bool XX_startGuardedJog(uint8_t mask,const StepJob jobs[3],const int32_t counts[3]);
bool XX_nmpcBusy();
void XX_nmpcGeometry(char key,const int32_t values[3]);
void XX_startNMPC(bool live);
void XX_nmpcSelectPath(char key,uint32_t value);
void XX_nmpcExperiment(char key,uint32_t value);   // o source, / speed cap (NMPC_CMD v13), ^ torque cap (v14)
void XX_nmpcTickISR(const int32_t counts[3],uint32_t sampleCycles);
void XX_serviceNMPC();
void XX_reportNMPC();
void XX_dumpNMPCLog();                              // * frame log as CSV
void XX_initComm();
void XX_serviceComm();
void XX_dropQueuedCommands();
bool XX_readCommand(uint8_t &command,uint32_t &argument);
void XX_write(const char *text);
void XX_printHelp();
void XX_resetReportWindow();
void XX_reportEncoder();
#endif
