// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package com.team2813;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.team2813.commands.DriveCommands;
import com.team2813.commands.ElevatorManualCommand;
import com.team2813.generated.TunerConstants;
import com.team2813.subsystems.drive.Drive;
import com.team2813.subsystems.drive.GyroIO;
import com.team2813.subsystems.drive.GyroIOPigeon2;
import com.team2813.subsystems.drive.ModuleIO;
import com.team2813.subsystems.drive.ModuleIOSim;
import com.team2813.subsystems.drive.ModuleIOTalonFX;
import com.team2813.subsystems.kicker.Kicker;
import com.team2813.subsystems.kicker.KickerIO;
import com.team2813.subsystems.kicker.KickerIOReal;
import com.team2813.subsystems.kicker.KickerIOSim;
import com.team2813.subsystems.shooter.Shooter;
import com.team2813.subsystems.shooter.ShooterIO;
import com.team2813.subsystems.shooter.ShooterIOReal;
import com.team2813.subsystems.shooter.ShooterIOSim;
import com.team2813.util.elevator.Elevator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.Set;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Elevator elevator;
  private ElevatorManualCommand elevatorManualCommand;
  private final Elevator shotblocker;
  private final Shooter shooter;
  private ElevatorManualCommand shotblockerManual;
  private final Kicker kicker;

  // Controller
  private final CommandXboxController driverController = new CommandXboxController(0);
  private final CommandXboxController operatorController = new CommandXboxController(1);
  private final CommandXboxController devController = new CommandXboxController(5);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  // TODO: Replace by preventing the motion profiling routine from completing when it reaches the
  // position.
  static final double ELEVATOR_PLEASE_STAY = 0.24;

  private static final String AUTO_VARIABLE_WAIT_TIME_NT = "Auto Variable Wait Time (sec)";

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    // Elevator Motor
    final TalonFXConfiguration ELEVATOR_MOTOR_CONFIGURATION =
        new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(InvertedValue.Clockwise_Positive)
                    .withNeutralMode(NeutralModeValue.Brake))
            .withSlot0(
                new Slot0Configs()
                    .withKP(0.6)
                    .withKI(0)
                    .withKD(0)
                    .withKS(0.04)
                    .withKV(0.12)
                    .withKA(0.05)
                    .withKG(0.24)); // Was 0.18

    TalonFX topElevatorMotor = new TalonFX(18, new CANBus("mech"));
    topElevatorMotor.getConfigurator().apply(ELEVATOR_MOTOR_CONFIGURATION);
    TalonFX bottomElevatorMotor = new TalonFX(19, new CANBus("mech"));
    bottomElevatorMotor.getConfigurator().apply(ELEVATOR_MOTOR_CONFIGURATION);

    // Shotblocker Motor
    final TalonFXConfiguration SHOTBLOCKER_MOTOR_CONFIGURATION =
        new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive))
            .withSlot0(
                new Slot0Configs()
                    .withKP(0.6)
                    .withKI(0)
                    .withKD(0)
                    .withKS(0.343)
                    .withKV(0.15)
                    .withKA(0.1)
                    .withKG(0));

    TalonFX shotblockerMotor = new TalonFX(20, new CANBus("mech"));
    shotblockerMotor.getConfigurator().apply(SHOTBLOCKER_MOTOR_CONFIGURATION);

    elevator =
        new Elevator.ElevatorBuilder()
            .withName("Elevator")
            .withElevatorConstants(Constants.VERTICAL_ELEVATOR_CONSTANTS)
            .withMotors(topElevatorMotor, bottomElevatorMotor)
            .withNetworkTable(NetworkTableInstance.getDefault().getTable("Subsystems"))
            .build();

    shotblocker =
        new Elevator.ElevatorBuilder()
            .withName("Shotblocker")
            .withElevatorConstants(Constants.HORIZONTAL_SHOTBLOCKER_CONSTANTS)
            .withMotors(shotblockerMotor)
            .withNetworkTable(NetworkTableInstance.getDefault().getTable("Subsystems"))
            .build();

    Preferences.initFloat(AUTO_VARIABLE_WAIT_TIME_NT, 2);

    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

        shooter = new Shooter(new ShooterIOReal());
        kicker = new Kicker(new KickerIOReal());

        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The
        // implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark
        // swerve
        // template) can be freely intermixed to support alternative hardware
        // arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        // new Drive(
        // new GyroIOPigeon2(),
        // new ModuleIOTalonFXS(TunerConstants.FrontLeft),
        // new ModuleIOTalonFXS(TunerConstants.FrontRight),
        // new ModuleIOTalonFXS(TunerConstants.BackLeft),
        // new ModuleIOTalonFXS(TunerConstants.BackRight));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        shooter = new Shooter(new ShooterIOSim());
        kicker = new Kicker(new KickerIOSim());
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        shooter = new Shooter(new ShooterIO() {});
        kicker = new Kicker(new KickerIO() {});
        break;
    }
    configureNamedCommands();

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    Command doNothingCommand =
        Commands.runOnce(
            () ->
                drive.setPose(
                    DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
                            == DriverStation.Alliance.Red
                        ? new Pose2d().rotateBy(Rotation2d.k180deg)
                        : new Pose2d()));

    // Set up SysId routines
    autoChooser.addDefaultOption("Do Nothing and Larp", doNothingCommand);
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Shoot Preloaded Fuel",
        Commands.deadline(
            Commands.waitSeconds(4),
            doNothingCommand,
            shooter.spoolShooterHubSpeedCommand(),
            Commands.sequence(Commands.waitSeconds(1), kicker.shootCommand())));

    // Configure the button bindings
    configureButtonBindings();
  }

  private void configureNamedCommands() {

    NamedCommands.registerCommand(
        "Variable_Wait_Command",
        Commands.defer(
            () -> Commands.waitSeconds(Preferences.getDouble(AUTO_VARIABLE_WAIT_TIME_NT, 2)),
            Set.of(drive)));
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // NOTE: Driver Controls Start
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX()));

    // Reset gyro to 0° when B button is pressed (Reorient)
    driverController
        .y()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));

    driverController
        .rightTrigger()
        .onTrue(
            Commands.sequence(
                elevator.moveToRotationMotionProfiled(
                    elevator.convertElevatorDistanceToMotorPosition(Inches.of(6.75))),
                Commands.parallel(
                    elevator.run(
                        () -> elevator.controlMotorsWithVoltage(Volts.of(ELEVATOR_PLEASE_STAY))),
                    shotblocker.moveToRotationMotionProfiled(
                        shotblocker.convertElevatorDistanceToMotorPosition(Inches.of(14))))))
        .onFalse(
            Commands.sequence(
                shotblocker.moveToRotationMotionProfiled(Rotations.of(0)),
                elevator.moveToRotationMotionProfiled(Rotations.of(0))));
    // NOTE: Driver Controls End

    // NOTE: Operator Controls Start
    // Don't bind kicker outtake because both can damage C-lion electronics
    //    driverController.rightBumper().whileTrue(kicker.shootCommand());

    // TODO: *Maybe needed,* ask drive if they want a "defense" button like this.
    // Switch to X pattern when X button is pressed
    operatorController.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    elevatorManualCommand =
        new ElevatorManualCommand(() -> -operatorController.getLeftY(), elevator, Volts.of(2.5));
    elevator.setDefaultCommand(elevatorManualCommand);

    shotblockerManual =
        new ElevatorManualCommand(() -> -operatorController.getRightY(), shotblocker, Volts.of(3));
    shotblocker.setDefaultCommand(shotblockerManual);

    // NOTE: Operator Controls End

    // NOTE: Dev Controls Start
    devController
        .povUp()
        .onTrue(
            elevator.moveToRotationMotionProfiled(
                elevator.convertElevatorDistanceToMotorPosition(Inches.of(6.75))));
    devController
        .povLeft()
        .onTrue(
            elevator.moveToRotationMotionProfiled(
                elevator.convertElevatorDistanceToMotorPosition(Inches.of(3.25))));
    devController.povDown().onTrue(elevator.moveToRotationMotionProfiled(Rotations.of(0)));

    devController
        .rightBumper()
        .onTrue(
            shotblocker.moveToRotationMotionProfiled(
                shotblocker.convertElevatorDistanceToMotorPosition(Inches.of(14))));
    devController
        .povRight()
        .onTrue(
            shotblocker.moveToRotationMotionProfiled(
                shotblocker.convertElevatorDistanceToMotorPosition(Inches.of(7))));
    devController.leftBumper().onTrue(shotblocker.moveToRotationMotionProfiled(Rotations.of(0)));

    // NOTE: Dev Controls End
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  // TODO: consider implementing this method if the constructor gets too messy.
  //  /**
  //   * Used to configure all of the {@code util.elevator.Elevator} instances.
  //   * Done so the not put too much code in the {@code RobotContainer} constructor.
  //   */
  //  public void configElevators() {
  //
  //  }
}
