// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class RobotContainer {
  private final TalonFX upShooter = new TalonFX(54, "GTX7130");
  private final TalonFX downShooter = new TalonFX(55, "GTX7130");
  private final TalonFX downShooter2 = new TalonFX(62, "GTX7130");

  private final CommandXboxController joystick = new CommandXboxController(0);

  private final VoltageOut m_voltReq = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true).withUpdateFreqHz(0);

  private final SysIdRoutine m_sysIdRoutine = new SysIdRoutine(
      new SysIdRoutine.Config(
          null, // Use default ramp rate (1 V/s)
          Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
          null, // Use default timeout (10 s)
                // Log state with Phoenix SignalLogger class
          (state) -> SignalLogger.writeString("state", state.toString())),
      new SysIdRoutine.Mechanism(
          (volts) -> {
            upShooter.setControl(m_voltReq.withOutput(volts.in(Volts)));
            downShooter.setControl(m_voltReq.withOutput(volts.in(Volts)));
            downShooter2.setControl(m_voltReq.withOutput(volts.in(Volts)));
          },
          null,
          new Subsystem() {}));

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return m_sysIdRoutine.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return m_sysIdRoutine.dynamic(direction);
  }

  public RobotContainer() {

    SignalLogger.setPath("/U/logs");
    configureBindings();
    joystick.leftBumper().onTrue(Commands.runOnce(SignalLogger::start));
    joystick.rightBumper().onTrue(Commands.runOnce(SignalLogger::stop));

    /*
    * Joystick A = quasistatic forward
    * Joystick B = quasistatic reverse
    * Joystick X = dynamic forward
    * Joystick Y = dyanmic reverse
    */

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(0.48));
    downShooter.getConfigurator().apply(config);
    downShooter.getConfigurator().apply(config);

    config.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(3.0));
    upShooter.getConfigurator().apply(config);

    joystick.a().whileTrue(sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    joystick.b().whileTrue(sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    joystick.x().whileTrue(sysIdDynamic(SysIdRoutine.Direction.kForward));
    joystick.y().whileTrue(sysIdDynamic(SysIdRoutine.Direction.kReverse));
  }

  private void configureBindings() {
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
