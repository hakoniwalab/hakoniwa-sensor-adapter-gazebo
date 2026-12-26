# hakoniwa-sensor-adapter-gazebo

Gazebo の [gz-sensors](https://github.com/gazebosim/gz-sensors) を、[hakoniwa-sensor-adapter](https://github.com/hakoniwalab/hakoniwa-sensor-adapter) の口（`IImuSensorAdapter` など）の裏に包むアダプタです。
物理の計算は使いません。ホストが渡す真値に、gz-sensors の誤差のモデル（ノイズ、ずれ、ゆっくり変わるずれ、分解能、測る周期）を当てはめます。
LiDAR だけは、ホストの世界に光線を飛ばして距離を得ます。ホストが Gazebo の世界を渡せば、このライブラリがその世界に光線を飛ばします（下の「LiDAR の光線」）。

対応しているセンサは、箱庭ドローン PRO の 5 つのセンサ、6 軸の力覚センサ、LiDAR（2D・3D）です。

| 口 | gz-sensors | 作る関数 |
|---|---|---|
| `IImuSensorAdapter`（ジャイロと加速度） | `ImuSensor` | `create_gz_imu_sensor_adapter` |
| `IMagSensorAdapter`（地磁気） | `MagnetometerSensor` | `create_gz_mag_sensor_adapter` |
| `IBaroSensorAdapter`（気圧） | `AirPressureSensor` | `create_gz_baro_sensor_adapter` |
| `IGpsSensorAdapter`（GPS） | `NavSatSensor` | `create_gz_gps_sensor_adapter` |
| `IForceTorqueSensorAdapter`（6 軸の力覚） | `ForceTorqueSensor` | `create_gz_force_torque_sensor_adapter` |
| `ILidarSensorAdapter`（LiDAR、2D・3D） | `CpuLidarSensor`（描画を使わない LiDAR。gz-sensors 10.2 以降） | `create_gz_lidar_sensor_adapter` |

## 使い方

```cpp
#include "hakoniwa/sensor_adapter/gazebo/gz_imu_sensor_adapter.hpp"

hakoniwa::sensor_adapter::ImuAdapterSetup setup{};
setup.config_path = "config/imu-noise.sdf";
setup.physics_step_ns = 1000000;  // 1 ms
std::string error;
auto imu = hakoniwa::sensor_adapter::gazebo::create_gz_imu_sensor_adapter(setup, error);
```

- 設定は SDFormat のファイルです。最初の `<model>` のリンクにある、その種類の最初の `<sensor>`（`imu`、`magnetometer`、`air_pressure`、`navsat`）を使います。例は `config/` にあります。
- `<pose>` は 0 にします。取り付け位置姿勢はホストが当てはめます。0 でなければ、作るときにエラーにします。
- 測る周期は `<update_rate>`（Hz）です。時刻 0 から、その周期の境目で測ります。

IMU・地磁気・気圧・GPS は `update_period_ns()` と `set_update_period_ns()` に対応します。IMU のジャイロと加速度は同じ周期を使い、`part_update_period_ns()` では両方を読めますが、`set_part_update_period_ns()` は現在と同じ周期だけを受け入れ、一方だけを違う周期にする変更は拒みます。周期の変更は、最後に測った値、ノイズ・ずれ・ドリフトの状態、乱数の続きをすべて保ち、何もリセットせず、次の刻みから新しい周期（時刻 0 からの倍数）と新しい `UpdateRate` を使います。`reset()` はセンサを作り直して設定の周期と空の保持値に戻しますが、プロセス全体の乱数列は巻き戻しません。

## 名前で選ぶ（実装「gazebo」）と JSON の定義ファイル

箱庭ロボットランタイムのように、センサの実装を名前で選ぶホストは、このライブラリを `gazebo` として使います（入口は `src/gazebo_implementation.cpp`）。

ビルドすると、共有ライブラリ `hakoniwa_gazebo_sensors`（Linux と macOS では `.so`）もできます。直接つながずに、設定の名前で起動時に開くホストが使います（hakoniwa-sensor-adapter の `docs/spec/implementation-loader.md`）。gz-sensors のライブラリは別に要ります。Windows では、まだ確かめていません。

```json
{"implementations": {"gazebo": "lib/hakoniwa_gazebo_sensors.so"}}
```

| 種別 | 作る関数 | 定義ファイル |
|---|---|---|
| `imu`、`mag`、`baro`、`gps`、`force_torque`、`lidar` | 上の表の関数 | SDFormat、またはその JSON の形 |
| `joint`（関節のエンコーダ） | `create_gz_joint_sensor_adapter` | JSON（`{"type": "joint", "update_rate": 50}`） |

- **関節：** gz-sensors には関節のセンサがありません。Gazebo は関節の状態を JointStatePublisher で出しますが、これはノイズも遅れもない真値です。この実装も同じく、関節の角度と角速度の真値を返します。書ける項目は測る周期 `update_rate`（Hz）だけで、省くか 0 なら毎ステップ測ります。
- **JSON の形：** 定義ファイルを JSON でしか読まないホストのために、SDFormat の `<sensor>` を 1 対 1 で JSON に写した形も読めます。拡張子が `.json` なら JSON として読み、SDFormat の文字列に戻して gz-sensors に渡します。

```json
{"type": "imu", "sdf_version": "1.11",
 "sensor": {"@name": "imu", "@type": "imu", "update_rate": 250, "imu": {"angular_velocity": {"x": {"noise": {"@type": "gaussian", "stddev": 0.0008726646}}}}}}
```

写し方：

| SDFormat | JSON |
|---|---|
| 属性 `type="gaussian"` | キー `"@type"`（文字列） |
| 子の要素 | 要素名のキー |
| 同じ名前の子が複数 | 配列（並びの順） |
| 中身だけの要素 | 数（整数・小数）か文字列（`"0 0 0"`、`"true"` など）。空なら `""` |
| 属性や子と一緒の中身 | キー `"#text"` |

- `type` はホストの種別名（`imu`、`mag`、`baro`、`gps`、`force_torque`）です。`sensor.@type` は gz-sensors の種類（`imu`、`magnetometer`、`air_pressure`、`navsat`、`force_torque`）で、省けます。
- JSON の `true`・`false`・`null` と、配列の中の配列は SDFormat に写せないので、作るときにエラーにします（場所を示します）。
- `config/` の `.sdf` の例には、それぞれ同じ名前の `.json` があります。同じ種で、SDF と JSON がまったく同じ値を出すことを試験で確かめています。

変換の道具（Python の標準ライブラリだけ）：

```bash
python3 tools/sdf_json.py to-json config/imu-noise.sdf -o /tmp/imu-noise.json
python3 tools/sdf_json.py to-sdf /tmp/imu-noise.json -o /tmp/imu-noise.sdf
python3 -m unittest discover -s tools -p 'test_*.py'
```

## 乱数

gz-sensors の乱数は、プロセス全体で 1 つです（`gz::math::Rand`）。

- アダプタを作るときに、`random_seed` で種を入れます。同じ種で作り直したアダプタは、同じ値の並びから始まります。
- リセットでは種を入れ直しません。入れ直すと、同じプロセスのほかの gz-sensors のセンサの並びまでやり直しになるからです。そのため、リセットのあとの値は、作った直後の値とは違います。
- センサを足す・呼ぶ順番を変える・別のスレッドから同時に呼ぶと、値の並びが変わります。
- 固定のずれ（`bias_mean`）は、読み込むときに 50 % の確率で符号が逆になります（gz-sensors の振る舞い）。

## 座標

口の座標は箱庭の決まりです。世界は NWU（x 北、y 西、z 上）、機体とセンサは FLU（x 前、y 左、z 上）です。
Gazebo の世界は ENU です。IMU と地磁気の計算（世界の量をセンサの軸に回す）は世界の軸の向きによらず、センサの軸は同じ FLU なので、変換はしません。GPS の速度だけは、`NavSatSensor` が ENU で持つので、NWU と ENU の間で直します。

## gz-sensors との対応

### IMU

| 口 | gz-sensors の `ImuSensor` |
|---|---|
| 角速度 | `SetAngularVelocity` |
| 比力 f | 重力を含まない加速度 a = f + R·g にして `SetLinearAcceleration`。gz-sensors が中で R·g を引くので、f に戻る |
| 世界からセンサへの回転、世界の重力 | `SetWorldPose`、`SetGravity` |
| 測った値 | `AngularVelocity()`、`LinearAcceleration()` |

### 地磁気

| 口 | gz-sensors の `MagnetometerSensor` |
|---|---|
| 世界の磁場（nT、NWU）、世界からセンサへの回転 | テスラに直して `SetWorldMagneticField`、`SetWorldPose`。gz-sensors がセンサの軸へ回す |
| 測った値（nT） | `MagneticField()` をナノテスラに直す |

SDF のノイズの値（`<magnetometer>` の `<x>` `<y>` `<z>`）は**テスラ**で書きます（10 nT なら `1e-8`）。

- gz-sensors は、1e-6 より小さい `precision` を 0 とみなして無視します。テスラで書く地磁気では、実際の分解能（数 nT〜数十 nT）は効きません。
- 地磁気のノイズは、時間の幅 0 で足されます。`dynamic_bias_stddev` を書いても、ずれは動きません。

### 気圧

| 口 | gz-sensors の `AirPressureSensor` |
|---|---|
| 高さ（海面から、m） | 基準の高さを 0 にし、`SetPose` の z に入れる |
| 海面の天気 | 使わない（海面 101325 Pa、288.15 K の標準大気に固定） |
| 測った気圧（Pa） | `AirPressureSensor` は気圧を読む関数を持たず、値を gz-transport のメッセージでだけ出す。アダプタは自分の配信を購読し、測った時刻のメッセージが届くのを待って値にする |

- 大気の式は、対流圏の標準大気（ジオポテンシャル高度、気温減率 0.0065 K/m）です。
- 気温と気圧高度は出しません（0 を返し、能力の表で宣言します）。
- ノイズは時間の幅 0 で足されます。`dynamic_bias_stddev` を書いても、ずれは動きません。
- gz-transport は、同じプロセスの購読者にも自分のスレッドから届けます。そのため、測るたびにスレッドを 1 回またぎます。

### GPS

| 口 | gz-sensors の `NavSatSensor` |
|---|---|
| アンテナの緯度・経度・高度 | `SetPosition` |
| 速度（NWU） | ENU（東・北・上）に直して `SetVelocity`。測った値は NWU に戻す |
| 測った位置と速度 | `Latitude()`、`Longitude()`、`Altitude()`、`Velocity()` |
| 測位の種類 | いつも 3（3D）。`NavSatSensor` は測位を失う受信機を表さない |
| 対地速度、進行方向、精度の推定、衛星の数 | 出さない（0 を返し、能力の表で宣言する） |

SDF のノイズの値は、**水平の位置が度**（緯度・経度にそのまま足す。1e-5 度で緯度方向に約 1.1 m）、垂直の位置がメートル、速度が m/s です。

- 同じ度を経度にも足すので、東の方向のノイズは、北の cos(緯度) 倍に縮みます（緯度 47.6° で 0.67 倍）。
- ノイズは時間の幅 0 で足されます。`dynamic_bias_stddev` を書いても、ずれは動きません。

### 力覚

| 口 | gz-sensors の `ForceTorqueSensor` |
|---|---|
| 真値（工具の側がロボットの側に及ぼす力とモーメント、センサの軸、センサの原点まわり） | 符号を反転して `SetForce`、`SetTorque`。gz-sensors は「親が子に及ぼす力」を受け取り、既定の `measure_direction`（`child_to_parent`）で反転して出すので、口と同じ向きの値が出る |
| 測った値 | `MeasuredWrench()`（ノイズを足したあと）。`Force()`・`Torque()` は渡した入力を返すので使わない |
| `<frame>` | `sensor` を使う。親・子の軸への回転は単位のまま（真値はセンサの軸で渡すため） |
| ゼロ点合わせ（`tare`） | gz-sensors にないので、false を返す |

- `<measure_direction>` を `parent_to_child` にすると、出力の向きが口と逆になります（gz-sensors の振る舞い）。
- ノイズは軸ごとに `<force>`・`<torque>` の `<x>`・`<y>`・`<z>` に書きます。固定のずれ、ゆっくり変わるずれ（1 次の Gauss-Markov）、分解能（`gaussian_quantized` の `precision`）が効きます。

### LiDAR

| 口 | gz-sensors |
|---|---|
| 定義 | `<sensor type="lidar">`（`gpu_lidar` は描画を使うので受け付けない） |
| 光線の向き | `GenerateRays()`。縦の列ごとに、横の角度の順。光線は最短の距離 `<range><min>` から始まる |
| 光線を当てる | ホストの `IRayCaster`（必須）。下の「LiDAR の光線」 |
| 距離 | `SetRaycastResults()` と `Ranges()`。当たらなければ +inf |
| ノイズ | `<lidar><noise>` の Gauss ノイズ。足したあと、最短と最長の距離で切る（切った測定には頭打ちの印が付く） |
| 配信 | しない（`Sensor::Update` は呼ばない。距離を topic に出すだけの処理のため） |

- 最短の距離より近い物は見えず、後ろの物を隠しません（Gazebo と同じ）。
- 1 回の測定の光線は、すべて同じ時刻に飛ばします。回転しながら測る LiDAR は表しません。
- ノイズの種類は `none` と `gaussian` だけです。ほかの種類は、作るときにエラーにします（gz-sensors は警告して無視します）。
- 反射の強さは出しません。

### LiDAR の光線

LiDAR は、ホストが渡す `IRayCaster` に光線を当ててもらいます。ホストの物理が Gazebo なら、ホストは Gazebo の世界をこのライブラリに渡し、このライブラリがその世界に光線を飛ばせます（hakoniwa-sensor-adapter の `RayCasterProvider`、`RayCastPhysics::kGazebo`。入口は `hako_ray_caster_provider_gazebo()`）。

| ホストが渡すもの | 中身 |
|---|---|
| model | ホストの `gz::sim::Server*` |
| data | その `gz::sim::EntityComponentManager*` |
| physics_version | gz-sim のメジャー版（このライブラリをビルドした版と違えば断る） |
| センサを付ける body | `<model>::<link>` |

- 光線は Gazebo の物理エンジンが、衝突の形に当てます。描画は使いません。
- 光線を飛ばすたびに、サーバーを**時間を止めたまま 1 回更新**します。物は動きませんが、ホストの system もその更新で 1 回呼ばれます。
- 世界は、物理エンジンが光線を飛ばせる設定でなければなりません。dartsim では衝突判定を bullet にします（`<physics><dart><collision_detector>bullet</collision_detector></dart></physics>`）。そうでない世界は、渡されたときに理由を示して断ります。
- 自分の機体の形を除く処理はありません。機体の形の中から始まる光線は、機体に当たります。LiDAR の最短の距離を、機体の外になるように決めてください。
- 見た目だけの形には当たりません。当たった物の番号は出しません（-1）。
- この部分は gz-sim が要ります。gz-sim が見つからないとき、または hakoniwa-sensor-adapter に Gazebo の世界の種類がないときは、ビルドから外れます（CMake の表示 `Rays into a host's Gazebo world (gz-sim): OFF`）。このリポジトリの pixi の環境には gz-sim を入れていません。

### すべてのセンサに共通

| 口 | gz-sensors |
|---|---|
| 1 刻み進める | `Sensor::Update(時刻, false)`。測ったときだけ true を返す |
| 測らなかった刻み | アダプタが前に測った値を返す（gz-sensors の getter は、最後に渡した入力やノイズを足す前の値を返すことがあるため） |
| リセット | gz-sensors にリセットがないため、センサを作り直す。乱数の種は入れ直さない（下の「乱数」） |
| 乱数の種 | アダプタを作るときに `gz::math::Rand::Seed`（プロセス全体で 1 つ） |
| 配信の口 | インスタンスごとに別の topic にする。名前にプロセスの番号を入れて、同じ PC のほかのプロセスとも混ざらないようにする |

能力の表で「ない」と宣言するもの：

- どのセンサにもない：センサの値の遅れ、頭打ち、ログの列（gz-sensors が、使っているずれの値を外に出さないため）、インスタンスごとの乱数（`deterministic_with_seed`）、別のスレッドからの同時の呼び出し
- IMU：IMU のフィルタ、ジャイロと加速度で別々の周期、較正の値
- 地磁気：硬鉄・軟鉄、ゆっくり変わるずれ、分解能
- 気圧：海面の天気、気温、気圧高度、ゆっくり変わるずれ
- GPS：進行方向、受信機の状態（精度・衛星の数）、ゆっくり変わるずれ
- 力覚：ローパス、非線形、較正の行列（目盛りの誤差・軸の干渉）、過負荷、ゼロ点合わせ
- LiDAR：回転しながらの測定、距離で変わる精度、反射の強さ、分解能

LiDAR は gz-sensors 10.2 以降（`cpu_lidar` のコンポーネント）が要ります。古い gz-sensors では LiDAR なしでビルドされ（CMake の表示 `LiDAR (gz-sensors cpu_lidar): OFF`）、実装「gazebo」は `lidar` を持ちません。

## ビルド（pixi、macOS・Windows・Linux）

依存（gz-sensors 10.2.0 とそのライブラリ、cmake、コンパイラ）は、conda-forge から [pixi](https://pixi.sh/) で入れます。
入る場所は、このリポジトリの中の `.pixi/` だけです。システムのパッケージ（Homebrew、apt）には触りません。

hakoniwa-sensor-adapter をこのリポジトリと同じ階層に置きます。2 つのリポジトリの親のディレクトリで、上から実行します。

```bash
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter.git
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter-gazebo.git
cd hakoniwa-sensor-adapter-gazebo
pixi run test
```

`pixi run test` は、依存を入れ、構成し、ビルドし、試験を流します。Windows では、Visual Studio 2022 の C++ ビルドツールが要ります。

- 環境の大きさは約 1.8 GB です（macOS arm64、245 パッケージ）。
- macOS では、ビルドした実行ファイルを初めて開くときだけ、十数秒待つことがあります。
- 乱数の並びは OS（C++ の標準ライブラリ）によって違います。同じ種で同じ値になるのは、同じ OS・同じ環境の中だけです。

## ビルド（Docker、Ubuntu 24.04 と Gazebo Jetty の apt）

hakoniwa-sensor-adapter をこのリポジトリと同じ階層に置きます。2 つのリポジトリの親のディレクトリで、上から実行します。

```bash
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter.git
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter-gazebo.git
docker build -t hako-gz-sensors:jetty hakoniwa-sensor-adapter-gazebo/docker
docker run --rm -v "$PWD:/work" hako-gz-sensors:jetty bash -c \
  "cmake -S hakoniwa-sensor-adapter-gazebo -B /tmp/build -DHAKONIWA_SENSOR_ADAPTER_GAZEBO_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/build -j && ctest --test-dir /tmp/build --output-on-failure"
```

### 依存

gz-sensors 10.2.0（Ubuntu 24.04、arm64）で測った値です。

| 何を | 結果 |
|---|---|
| apt で入るパッケージ | 562 個（gz-sensors の開発パッケージと、その依存） |
| 実行に要るライブラリ | 37 個、約 29 MB（libc と libstdc++ を除く。IMU の試験で測定） |
| 実行に要らないもの | gz-rendering、OGRE などの描画のライブラリ |

実行に要る主なライブラリは次のとおりです。

- gz-sensors と IMU のコンポーネント、gz-common、gz-math、gz-msgs、gz-transport、gz-utils、sdformat
- protobuf、ZeroMQ、Zenoh、tinyxml2、urdfdom、spdlog、fmt

ビルドのときは、次の 2 つを足します（`docker/Dockerfile` に入っています）。

- `libgz-common7-profiler-dev`：gz-sensors の CMake の設定が要求しますが、gz-sensors の開発パッケージは連れてきません。
- `libgl-dev`：gz-sensors の CMake の設定は、IMU だけを使う場合でも gz-rendering を探し、gz-rendering が OpenGL の開発ファイルを要求します。

### 通信

gz-sensors は、センサを読み込むときに gz-transport の配信の口を作ります。このとき、プロセスに受信と配信のスレッドが立ち、マルチキャストで相手を探す処理が始まります。
同じ PC のほかの Gazebo と混ざらないようにするには、環境変数 `GZ_PARTITION` を分けます。

## ライセンス

MIT。gz-sensors とその依存は、それぞれのライセンス（gz-sensors は Apache-2.0）に従います。
