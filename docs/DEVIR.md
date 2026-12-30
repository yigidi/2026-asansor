# Devir notu

Bu dosya bulut oturumundan yerel oturuma geçiş içindir. İş bitince silinebilir.

**Durum**
- Dal: `claude/cool-gates-n0xsc9`.
- Adım 0 yerelde derlendi, hata çıkmadı.
- **Karar: REPLAY modu yok.** Koddan ve plandan çıkarıldı. Adım 1'in tek gerekçesi replay olduğu için Adım 1 de gereksiz kaldı.
- Adım 2 (`RealElevator`) yazıldı, derlendi ve sanal motorlarla denendi. Gerçek robotta denenmedi.
- Adım 3 (`ElevatorSim`) yazıldı, `ElevatorSimTest` geçiyor.
- Adım 4 (`Elevator`) yazıldı, `ElevatorTest` geçiyor.
- Sıradaki: Adım 5.
- Aşağıdaki plan kullanıcı tarafından onaylandı. Her adım sonunda derle, ne yapıldığını Türkçe anlat, onay bekle.
- Plandaki `/home/user/2026-baller` bulut yoluydu. Kaynak depo: `kaiser6989/2026-BALLER` (özel). Yerelde yoksa kullanıcıya yerini sor. BALLER'a yazma, yalnızca oku.
- Plandaki ağ izni maddesi yalnızca bulut içindi, yerelde gerekmez.

---

# 2026-asansor: Asansör + Swerve (AdvantageKit, maple-sim)

## Context

Takım 6989'un alıştırma robotu: asansör + swerve, WPILib **2026**, AdvantageKit 26.0.2, Phoenix 6 26.3.1. Belirli bir oyun yok.

Bugünkü durum: `ElevatorConstants` ve `ElevatorIO` yazılmış, `Elevator` boş, IO implementasyonları yok, swerve yok. `RobotContainer` hâlâ WPILib örneği.

**Senin kararların**
- Önce asansör (4 dosyalı yapı), sonra swerve.
- Swerve: Phoenix Tuner X üretimi. `CommandSwerveDrivetrain` ve `TunerConstants` 2026-BALLER'dan. YAGSL yok.
- TalonFX + CANcoder. Sim: maple-sim.
- Vision, hizalama ve asansör yüksekliğine göre hız sınırı şimdilik yok.
- Adım adım: ben yazarım ve anlatırım, sen onaylayınca sonraki adıma geçeriz.

**Bilinmesi gereken sınır:** CTRE swerve donanımı kendi içinde yönetir. Asansörde girdiler ve çıktılar loglanır, swerve'de yalnızca çıktılar (BALLER'daki gibi).

## Asansörün 4 dosyası (`subsystems/elevator/`)

| Dosya | Görevi |
|---|---|
| `ElevatorIO` | Donanım arayüzü + `@AutoLog` girdiler (var, aynen kalır) |
| `RealElevator implements ElevatorIO` | Gerçek robot: 2 TalonFX, leader + follower |
| `ElevatorSim extends RealElevator` | Aynı motor kodu + fizik simülasyonu |
| `Elevator` | Subsystem: komutlar, loglama, alarmlar. Donanımı bilmez |

`ElevatorConstants` bunların yanında sabit dosyası olarak kalır.

**İsim notu:** WPILib'in fizik sınıfının adı da `ElevatorSim`. Bizim `ElevatorSim.java` içinde onu tam adıyla (`edu.wpi.first.wpilibj.simulation.ElevatorSim`) kullanırız, import edilmez. Çalışmasına engel değil.

## Adımlar (her biri ayrı commit, sonunda durup onayını beklerim)

### Adım 0: Zemin
- `vendordeps/`: YAGSL ile yalnızca onun istediği ReduxLib, ThriftyLib ve REVLib kaldırılır (kodda kullanan yok).
- `Constants.java`: AdvantageKit şablonundaki `Mode { REAL, SIM }` + `currentMode`.
- `Robot.java`: `currentMode`'a göre logger kurulumu.
- Example* sınıfları ve `Autos` silinir, `RobotContainer` sadeleşir.
- Bu ortamda derlemek için ağ izni: `frcmaven.wpi.edu`, `maven.ctr-electronics.com`, `shenzhen-robotics-alliance.github.io`. Onay kartı çıkarırım.

### Adım 1: `ElevatorIO` (iptal)
- REPLAY olmadığı için `default {}` gövdelerine gerek yok, `ElevatorIO` aynen kalır.

### Adım 2: `RealElevator`
- Leader `leaderConfig()`, follower `motorConfig()` alır. Follower: `new Follower(LEADER_ID, FOLLOWER_ALIGNMENT)`.
- `setPosition`: metre / `METERS_PER_ROTATION`, `MotionMagicVoltage`. SysId: `VoltageOut`. Bırakma: `NeutralOut`.
- Config uygulaması hata alırsa 5 kez denenir. Sinyaller tek seferde `refreshAll` ile okunur; follower'ın ihtiyaç duyduğu leader sinyalleri `optimizeBusUtilization` öncesi açık tutulur.
- Açılışta konum 0 kabul edilir: **robot açılırken asansör en altta olmalı** (limit switch yok).

### Adım 3: `ElevatorSim`
- BALLER `SimIntakePivot` deseni: gerçek `TalonFX` + `getSimState()`, fizik WPILib `ElevatorSim`. Böylece Motion Magic, kG ve soft limit simde de aynı config ile çalışır.
- WPILib `ElevatorSim`, yazdığın `SIM_KV` / `SIM_KA` ile kurulur. Motor modeli 2x Kraken X60 varsayımı.
- maple-sim yalnızca şasi ve sahayı simüle eder, asansör fiziği bu yüzden WPILib'den gelir.

### Adım 4: `Elevator`
- `periodic`: `updateInputs` + `Logger.processInputs("Elevator", inputs)`.
- Hedef 0 ile `MAX_HEIGHT` arasına sınırlanır. `atGoal()` `TOLERANCE` kullanır.
- Komutlar: `goToHeight(m)`, `sysIdQuasistatic/Dynamic`, `stop`. Disable olunca hedef mevcut konuma sıfırlanır ki enable'da asansör fırlamasın.
- Alarmlar: motor bağlantısı koptu, sıcaklık > `OVERHEAT_CELSIUS`. AdvantageScope için `LoggedMechanism2d`.

### Adım 5: `RobotContainer` bağlantısı
- Moda göre IO seçimi: REAL `RealElevator`, SIM `ElevatorSim`.
- Tuşlar (kol 0): A = en alt (0 m), X = `LOW_HEIGHT`, Y = `HIGH_HEIGHT`. SysId yalnızca test modunda, d-pad'de.

### Adım 6: Swerve'i taşıma (kaynak: `/home/user/2026-baller`)
- `generated/TunerConstants.java`: aynen. CAN ID'ler `Swerve` CANivore hattında 1-8, asansörün 10-11'i ile çakışmaz.
- `util/MapleSimSwerveDrivetrain.java` ve `vendordeps/maple-sim.json` (0.4.0-beta): aynen.
- `subsystems/CommandSwerveDrivetrain.java`: sürüş, SysId, odometri ve maple-sim kalır.
  - Vision tamamen çıkar: `addVisionMeasurement` (iki sürümü), `samplePoseAt`, `VisionConstants` ve kamera pozları. PhotonVision vendordep'i eklenmez.
  - Shooter ve oyun kodu çıkar: `ShootingParameters`, `getShootingInterpolation`, `getFeedTranslation`, `setAutoSotm`, `inBumpZone`, `isFacingCorrectAngle`, `driveFacingAngle`, FuelSim, RobotBumpSim, `InterpolationConstants` / `FieldConstants` kullanımı.
  - Düzelt: BALLER'da `SimulatedArena.simulationPeriodic()` iki yerden çağrılıyor (4 ms'lik Notifier ve 20 ms'lik `simulationPeriodic`), yani sim fazladan ilerliyor. Yalnızca Notifier kalacak. BALLER'a dokunmam.
- `RobotContainer`: field-centric sürüş (sol çubuk + sağ çubuk X), Start = yön sıfırla, sol bumper = robot-centric, sağ bumper = X fren. BALLER'daki `controlMode` yapısı yerine doğrudan komutlar.

## Doğrulama
- Her adımda `./gradlew build`.
- JUnit: (1) sahte IO ile `Elevator` hedef sınırlama ve `atGoal`; (2) `ElevatorSim` ile 0 → `HIGH_HEIGHT` → 0, tolerans içinde oturuyor ve `MAX_HEIGHT` aşılmıyor.
- `./gradlew simulateJava`: burada ekransız açılış ve NT/log kontrolü. Kolla sürüş ve AdvantageScope görüntüsünü sen kendi bilgisayarında denersin.
- Gerçek robotta test edemem. İlk denemede kontrol edilecekler: `FOLLOWER_ALIGNMENT` yönü (ters ise motorlar birbirine karşı çalışır), pozitif voltajın asansörü kaldırması, `GEARING` ve `DRUM_RADIUS`. Düşük voltajla başlanmalı.

## Git
`claude/cool-gates-n0xsc9` dalına adım adım commit ve push. İstemediğin sürece PR açmam.
