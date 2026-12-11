#include "autoaim_feeder_command.hpp"
#include "tap/control/subsystem.hpp"
#include "communicators/jetson/jetson_protocol.hpp"
#include "subsystems/feeder/complex_commands/feeder_limit_command.hpp"
#include "subsystems/feeder/complex_commands/feeder_limit_command.hpp"
#include "subsystems/feeder/complex_commands/feeder_shot_timing_command.hpp"
#include "subsystems/feeder/control/feeder.hpp"
#include "utils/ref_system/ref_helper_turreted.hpp"
#include "utils/tools/common_types.hpp"
#include "drivers.hpp"

#ifdef FEEDER_COMPATIBLE

namespace src::Feeder {

AutoAimFeederState autoAimFeederStateDisplay = AutoAimFeederState::IDLE;

AutoAimFeederCommand::AutoAimFeederCommand(
    src::Drivers* drivers,
    FeederSubsystem* feeder,
    src::Utils::RefereeHelperTurreted* refHelper,
    int UNJAM_TIMER_MS)
    : TapComprisedCommand(drivers),
      drivers(drivers),
      feederLimitCommand(drivers, feeder, refHelper, UNJAM_TIMER_MS),
      feederShotTimingCommand(drivers, feeder, refHelper, UNJAM_TIMER_MS)
{
    addSubsystemRequirement(dynamic_cast<tap::control::Subsystem*>(feeder));
    comprisedCommandScheduler.registerSubsystem(dynamic_cast<tap::control::Subsystem*>(feeder));
}

void AutoAimFeederCommand::initialize() {
    descheduleIfScheduled(this->comprisedCommandScheduler, &feederLimitCommand, true);
    descheduleIfScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand, true);
    currentState = AutoAimFeederState::IDLE;
    noTargetTimer.stop();
}

void AutoAimFeederCommand::execute() {
    bool jetsonOnline = drivers->cvCommunicator.isJetsonOnline();
    Informants::Vision::CVState autoAimState = drivers->cvCommunicator.getLastValidAimMessage().cvState;

    if (!jetsonOnline) {
        descheduleIfScheduled(this->comprisedCommandScheduler, &feederLimitCommand, true);
        descheduleIfScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand, true);
        currentState = AutoAimFeederState::IDLE;
        noTargetTimer.stop();
        return;
    }
    autoAimFeederStateDisplay = currentState;
    switch (currentState) {
        case AutoAimFeederState::IDLE:
            if (autoAimState == Informants::Vision::CONTINUOUS_FIRE) {
                scheduleIfNotScheduled(this->comprisedCommandScheduler, &feederLimitCommand);
                currentState = AutoAimFeederState::CONTINUOUS_FIRE;
            } else if (autoAimState == Informants::Vision::SHOT_TIMING) {
                scheduleIfNotScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand);
                currentState = AutoAimFeederState::SHOT_TIMING;
            }
            break;

        case AutoAimFeederState::CONTINUOUS_FIRE:
            if (autoAimState == Informants::Vision::SHOT_TIMING) {
                noTargetTimer.stop();
                descheduleIfScheduled(this->comprisedCommandScheduler, &feederLimitCommand, true);
                scheduleIfNotScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand);
                currentState = AutoAimFeederState::SHOT_TIMING;
            } else if (autoAimState == Informants::Vision::NO_TARGET) {
                if (noTargetTimer.isStopped()) noTargetTimer.restart(NO_TARGET_IDLE_TIMEOUT_MS);
                if (noTargetTimer.isExpired()) {
                    descheduleIfScheduled(this->comprisedCommandScheduler, &feederLimitCommand, true);
                    currentState = AutoAimFeederState::IDLE;
                    noTargetTimer.stop();
                }
            } else {
                noTargetTimer.stop();
            }
            break;

        case AutoAimFeederState::SHOT_TIMING:
            if (autoAimState == Informants::Vision::CONTINUOUS_FIRE) {
                noTargetTimer.stop();
                descheduleIfScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand, true);
                scheduleIfNotScheduled(this->comprisedCommandScheduler, &feederLimitCommand);
                currentState = AutoAimFeederState::CONTINUOUS_FIRE;
            } else if (autoAimState == Informants::Vision::NO_TARGET) {
                if (noTargetTimer.isStopped()) noTargetTimer.restart(NO_TARGET_IDLE_TIMEOUT_MS);
                if (noTargetTimer.isExpired()) {
                    descheduleIfScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand, true);
                    currentState = AutoAimFeederState::IDLE;
                    noTargetTimer.stop();
                }
            } else {
                noTargetTimer.stop();
            }
            break;
    }
    comprisedCommandScheduler.run();
}

void AutoAimFeederCommand::end(bool interrupted) {
    descheduleIfScheduled(this->comprisedCommandScheduler, &feederLimitCommand, interrupted);
    descheduleIfScheduled(this->comprisedCommandScheduler, &feederShotTimingCommand, interrupted);
}

bool AutoAimFeederCommand::isReady() { return true; }

bool AutoAimFeederCommand::isFinished() const { return false; }

} // namespace src::Feeder

#endif // #ifdef FEEDER_COMPATIBLE


