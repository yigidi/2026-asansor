package frc.robot.subsystems.elevator;

import java.util.function.Supplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;

/** Gerçek robottaki asansör: bir lider ve onu takip eden bir TalonFX. */
public class RealElevator implements ElevatorIO {
  private static final int CONFIG_ATTEMPTS = 5;
  private static final double FAST_SIGNAL_HZ = 100.0;
  private static final double SLOW_SIGNAL_HZ = 50.0;
  private static final double TEMP_SIGNAL_HZ = 4.0;

  // protected: ElevatorSim aynı motorların sanal halini kullanır
  protected final TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID);
  protected final TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID);

  // Kontrol istekleri bir kez oluşturulur, her çağrıda yalnızca değeri değişir
  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0.0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final NeutralOut neutralRequest = new NeutralOut();

  // SensorToMechanismRatio ayarlı olduğu için konum ve hız tambur dönüşü cinsindendir
  private final StatusSignal<Angle> position = leader.getPosition();
  private final StatusSignal<AngularVelocity> velocity = leader.getVelocity();

  private final StatusSignal<Voltage> leaderVolts = leader.getMotorVoltage();
  private final StatusSignal<Current> leaderStatorCurrent = leader.getStatorCurrent();
  private final StatusSignal<Current> leaderSupplyCurrent = leader.getSupplyCurrent();
  private final StatusSignal<Temperature> leaderTemp = leader.getDeviceTemp();

  private final StatusSignal<Voltage> followerVolts = follower.getMotorVoltage();
  private final StatusSignal<Current> followerStatorCurrent = follower.getStatorCurrent();
  private final StatusSignal<Current> followerSupplyCurrent = follower.getSupplyCurrent();
  private final StatusSignal<Temperature> followerTemp = follower.getDeviceTemp();

  // Tek bir kayıp CAN paketi "bağlantı koptu" sayılmasın
  private final Debouncer leaderConnected = new Debouncer(0.5, DebounceType.kFalling);
  private final Debouncer followerConnected = new Debouncer(0.5, DebounceType.kFalling);

  public RealElevator() {
    retry("lider ayarları", () -> leader.getConfigurator().apply(ElevatorConstants.leaderConfig()));
    retry("takipçi ayarları", () -> follower.getConfigurator().apply(ElevatorConstants.motorConfig()));

    // Limit switch yok: kod başlarken asansörün en altta olduğu kabul edilir
    retry("konum sıfırlama", () -> leader.setPosition(0.0));

    // Takipçi, liderin çıkış sinyallerini dinler. Bunlar optimizeBusUtilization'dan önce
    // açılmazsa kapatılır ve takipçi çalışmaz.
    retry(
        "hızlı sinyaller",
        () ->
            BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_HZ,
                position,
                velocity,
                leaderVolts,
                leader.getDutyCycle(),
                leader.getTorqueCurrent()));
    retry(
        "yavaş sinyaller",
        () ->
            BaseStatusSignal.setUpdateFrequencyForAll(
                SLOW_SIGNAL_HZ,
                leaderStatorCurrent,
                leaderSupplyCurrent,
                followerVolts,
                followerStatorCurrent,
                followerSupplyCurrent));
    retry(
        "sıcaklık sinyalleri",
        () -> BaseStatusSignal.setUpdateFrequencyForAll(TEMP_SIGNAL_HZ, leaderTemp, followerTemp));
    retry("CAN optimizasyonu", () -> ParentDevice.optimizeBusUtilizationForAll(leader, follower));

    follower.setControl(
        new Follower(ElevatorConstants.LEADER_ID, ElevatorConstants.FOLLOWER_ALIGNMENT));
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position,
        velocity,
        leaderVolts,
        leaderStatorCurrent,
        leaderSupplyCurrent,
        leaderTemp,
        followerVolts,
        followerStatorCurrent,
        followerSupplyCurrent,
        followerTemp);

    inputs.leaderConnected =
        leaderConnected.calculate(
            BaseStatusSignal.isAllGood(
                position,
                velocity,
                leaderVolts,
                leaderStatorCurrent,
                leaderSupplyCurrent,
                leaderTemp));
    inputs.followerConnected =
        followerConnected.calculate(
            BaseStatusSignal.isAllGood(
                followerVolts, followerStatorCurrent, followerSupplyCurrent, followerTemp));

    inputs.positionMeters = position.getValueAsDouble() * ElevatorConstants.METERS_PER_ROTATION;
    inputs.velocityMetersPerSec =
        velocity.getValueAsDouble() * ElevatorConstants.METERS_PER_ROTATION;

    inputs.leaderAppliedVolts = leaderVolts.getValueAsDouble();
    inputs.leaderStatorCurrentAmps = leaderStatorCurrent.getValueAsDouble();
    inputs.leaderSupplyCurrentAmps = leaderSupplyCurrent.getValueAsDouble();
    inputs.leaderTempCelsius = leaderTemp.getValueAsDouble();

    inputs.followerAppliedVolts = followerVolts.getValueAsDouble();
    inputs.followerStatorCurrentAmps = followerStatorCurrent.getValueAsDouble();
    inputs.followerSupplyCurrentAmps = followerSupplyCurrent.getValueAsDouble();
    inputs.followerTempCelsius = followerTemp.getValueAsDouble();
  }

  @Override
  public void setPosition(double meters) {
    leader.setControl(
        positionRequest.withPosition(meters / ElevatorConstants.METERS_PER_ROTATION));
  }

  @Override
  public void setSysIdVoltage(Voltage volts) {
    leader.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void neutralMotors() {
    leader.setControl(neutralRequest);
  }

  /** Açılışta CAN hattı meşgul olabilir; işlem başarılı olana kadar birkaç kez dener. */
  private static void retry(String name, Supplier<StatusCode> action) {
    StatusCode status = StatusCode.OK;
    for (int i = 0; i < CONFIG_ATTEMPTS; i++) {
      status = action.get();
      if (status.isOK()) {
        return;
      }
    }
    DriverStation.reportError("Asansör: " + name + " uygulanamadı: " + status, false);
  }
}
