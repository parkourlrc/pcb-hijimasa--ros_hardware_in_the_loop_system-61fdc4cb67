[English](README.md) | **日本語**

# ROS Hardware-in-the-Loop Simulation System

安価なマイコンと汎用 USB デバイスを活用して、ROS 2 ロボットの **物理通信経路を含む Hardware-in-the-Loop Simulation (HILS)** を実現するプロジェクト。

UVCカメラの動作確認（Isaac Simからのシミュレーション映像を伝送）
![UVCカメラの動作確認](./figs/uvc_camera_hils.gif)

Livox MID360の動作確認（ros2 bagのデータをトピックではなく元のプロトコルで伝送）
![Livox MID360の動作確認](./figs/livox_mid360_hils.gif)

RC サーボ PWM 取り込みの動作確認（Arduino 制御器が出力する PWM を計測して JointState としてパブリッシュ）
![RC サーボ PWM HILS 動作確認](./figs/pwm_servo_hils.gif)

## 概要

ソフトウェアシミュレーション（Gazebo / Unity / Isaac Sim）ではセンサドライバや物理通信経路がバイパスされる。本プロジェクトでは、シミュレータの出力を実機センサのプロトコル（UDP, UART, USB UVC, I2C 等）に変換し、実機と同一のドライバスタックを使ってテストする HILS 環境を **数千円の部品代** で構築する。

## リポジトリ構成

```
ros_hardware_in_the_loop_system/
├── ros2_hils_bridge/                     # ROS 2 パッケージ群 (サブモジュール)
├── firmware/                             # RP2040 / ESP32 ファームウェア
│   ├── common/                           #   共通ヘッダ (HILS フレームプロトコル)
│   ├── rp2040_camera_uvc/                #   UVC カメラ (Pico#2)
│   ├── rp2040_camera_uvc_spi_sender/     #   USB-CDC -> SPI 中継 (Pico#1)
│   ├── rp2040_actuator_servo_pwm/        #   RC サーボ PWM 取り込み（制御器出力の計測・評価）
│   ├── rp2040_encoder_quadrature/        #   クワドラチャエンコーダ A/B 出力
│   ├── rp2040_imu_invensense_mpu6050/    #   I2C スレーブ MPU-6050 レジスタマップ
│   ├── rp2040_ethernet_bridge/           #   Ethernet ブリッジ (参考実装)
│   └── esp32_can_bridge/                 #   CAN ブリッジ (参考実装)
├── docs/                                 # アーキテクチャ、BOM、検証手順
└── hardware/                             # 回路図、筐体 (予定)
```

### サブモジュール: ros2_hils_bridge

ROS 2 パッケージ群は `ros2_hils_bridge/` に分離されており、`colcon_ws/src` に直接クローンしてビルドできる。詳細は [ros2_hils_bridge/README.md](ros2_hils_bridge/README.md) を参照。

## 命名規則

新しいエミュレータを追加する際にぶれないよう、パッケージ・ファームウェアともに **2 段階の命名パターン** を採用している：

```
ros2_hils_bridge/hils_bridge_<sensor_type>/hils_bridge_<sensor_type>_<protocol_or_vendor_series>/
firmware/rp2040_<sensor_type>_<protocol_or_vendor_series>/
```

- **`<sensor_type>`** — 物理／機能カテゴリ: `lidar`, `camera`, `gps`, `imu`, `actuator`, `encoder`, `can`
- **`<protocol_or_vendor_series>`** — 以下のルールで選ぶ：
  - **業界標準プロトコル** (UVC, NMEA0183, PWM, quadrature 等) → プロトコル名そのものを使う。任意のベンダーで使い回せることを示す (例: `hils_bridge_camera_uvc`, `hils_bridge_gps_nmea0183`)
  - **ベンダー固有プロトコル** → `<ベンダー>_<シリーズ>` 形式。パッケージの実装範囲を曖昧にしない (例: `hils_bridge_lidar_livox_mid360`, `hils_bridge_imu_witmotion_wt901`, `hils_bridge_imu_invensense_mpu6050`)。同一ベンダーでも世代やシリーズで非互換になりがちなので必ずシリーズ名まで含める

新規追加時はまずセンサ種別を決め、対応プロトコルが業界標準なら標準名を、ベンダー固有なら `<ベンダー>_<シリーズ>` を選ぶ。ROS パッケージ名と対応する firmware ディレクトリは常に一致させる。

## 実装状態

### 方面 A: PC 開発者向け（マイコン不要）

| デバイス | 方式 | ROS パッケージ | ファームウェア | 状態 |
|---------|------|--------------|-------------|------|
| Livox Mid-360 | USB-LAN + SW | hils_bridge_lidar_livox_mid360 | 不要 | 実装済・**動作確認済** |
| Velodyne VLP-16 | USB-LAN + SW | hils_bridge_lidar_velodyne_vlp16 | 不要 | 実装済・**動作確認済** |
| Ouster OS1 | USB-LAN + SW | hils_bridge_lidar_ouster_os1 | 不要 | 実装済・**動作確認済**[^ouster-note] |
| Hokuyo YVT-35LX | USB-LAN + SW | hils_bridge_lidar_hokuyo_yvt35lx | 不要 | 実装済・**動作確認済**[^yvt-note] |
| GPS (NMEA 0183) | FT234X x 2 | hils_bridge_gps_nmea0183 | 不要 | 実装済・**動作確認済** |
| IMU (Witmotion WT901) | FT234X x 2 | hils_bridge_imu_witmotion_wt901 | 不要 | 実装済・**動作確認済**[^witmotion-note] |

[^ouster-note]: Ouster はエミュレータ側で HTTP REST API (port 80) を提供するため Docker では `sysctls: net.ipv4.ip_unprivileged_port_start=80` が必要。詳細は [docs/hils_verification_guide.md](docs/hils_verification_guide.md#13-ouster-os1) を参照。
[^yvt-note]: YVT-35LX エミュレータは VSSP 2.1 を TCP で提供する（制御と計測を 1 ソケットに多重化）ため、ループバック E2E では NIC の増設が不要。`bash ros2_hils_bridge/tools/run_yvt35lx_e2e.sh` で実ドライバ `urg3d_node2` を駆動する。他の被試験ドライバと同様に本リポジトリには同梱していないが、docker イメージが `livox_ros_driver2` や `witmotion_ros` と同じくワークスペースへ clone する。ホスト側で動かす場合は `git clone --recursive https://github.com/Hokuyo-aut/urg3d_node2` を自分の colcon ワークスペースへ置く（ビルドに `ros-<distro>-laser-proc` と `ros-<distro>-diagnostic-updater` が必要）。この回帰でドライバ側の欠陥（VSSP ストリームのバイト破損で `urg3d_node2` が segfault）も判明しており、[docs/fault_injection_implementation_policy.md](docs/fault_injection_implementation_policy.md) 22.5 節に記録している。
[^witmotion-note]: IMU エミュレータは WT901 標準の 4 種パケット (0x51 加速度 / 0x52 角速度 / 0x53 オイラー / 0x59 クォータニオン) を出力するため、`witmotion_ros` (ElettraSciComp) のデフォルト `use_native_orientation: true` のまま動作する。ドライバビルドには `libqt5serialport5-dev` が必要（Dockerfile 反映済）。詳細は [docs/hils_verification_guide.md](docs/hils_verification_guide.md#22-シリアルimu-witmotion-wt901) を参照。

### 方面 B: マイコン開発者向け（RP2040 ファームウェア）

| デバイス | 方式 | ROS パッケージ | ファームウェア | 状態 |
|---------|------|--------------|-------------|------|
| USB カメラ | RP2040 UVC | hils_bridge_camera_uvc | rp2040_camera_uvc + rp2040_camera_uvc_spi_sender | 実装済・**動作確認済** |
| RC サーボ（取り込み） | RP2040 PIO パルス幅計測 | hils_bridge_actuator_servo_pwm | rp2040_actuator_servo_pwm | 実装済・**動作確認済**（Arduino PWM → JointState） |
| クワドラチャエンコーダ | RP2040 PIO | hils_bridge_encoder_quadrature | rp2040_encoder_quadrature | 実装済・未検証 |
| I2C IMU (MPU-6050) | RP2040 I2C slave | hils_bridge_imu_invensense_mpu6050 | rp2040_imu_invensense_mpu6050 | 実装済・未検証 |

## クイックスタート

### ROS 2 パッケージのビルド

```bash
cd ~/colcon_ws/src
git clone --recursive https://github.com/<your-org>/ros_hardware_in_the_loop_system.git
# または ros2_hils_bridge のみ:
# git clone https://github.com/<your-org>/ros2_hils_bridge.git

cd ~/colcon_ws
colcon build
source install/setup.bash
```

### ファームウェアのビルド（RP2040 使用時のみ）

```bash
cd firmware/rp2040_camera_uvc
mkdir build && cd build
cmake .. -DPICO_SDK_PATH=~/pico-sdk
make -j$(nproc)
# build/rp2040_camera_uvc.uf2 を BOOTSEL モードの Pico にコピー
```

## 正常系の確認

どのエミュレータも確認の型は同じで、シミュレーション側からセンサデータを
与え、実機側で**ベンダ純正の実ドライバ**を動かし、そのドライバ自身の
トピックを見る。配線・IP・コンテナ構成は
[動作確認手順書](docs/hils_verification_guide.md)にあるので、ここでは
確認そのものだけを示す。

| デバイス | エミュレータへの入力 | ドライバ側で確認するもの | 期待値 |
|---------|-------------------|---------------------|-------|
| Livox Mid-360 | `PointCloud2`（rosbag またはシミュレータ） | `livox_ros_driver2` → `/livox/lidar` | 約 10 Hz |
| Velodyne VLP-16 | `PointCloud2` | `velodyne_driver` + `velodyne_pointcloud` → `/velodyne_points` | 約 10 Hz |
| Ouster OS1 | `PointCloud2`（+ `Imu`） | `ouster_ros` → `/ouster/points` | 約 10 Hz |
| Hokuyo YVT-35LX | `/sim_points` の `PointCloud2` | `urg3d_node2` → `/hokuyo_cloud2`、`/imu` | 20 Hz、2590 点/フレーム |
| GPS (NMEA 0183) | `/gps/fix` の `NavSatFix`（+ `/gps/vel` の `TwistStamped`） | `nmea_navsat_driver` → `/fix`、`/vel` | 1 Hz、緯度経度が入力と一致 |
| IMU (WT901) | `/imu/data` の `Imu` を 50 Hz | `witmotion_ros` → `/imu` | 約 25 Hz |
| IMU (MPU-6050, I2C) | `/imu/data` の `Imu` | I2C マスターの `[STAT]` 行 | `WHO_AM_I=0x68`、`ACCEL_Z≈16384`（1 g） |
| USB カメラ (UVC) | `/image_raw` の `Image` | `v4l2-ctl --list-devices` の後 `usb_cam` → `/image_raw` | 15 fps、MJPEG のみ |
| RC サーボ PWM | 制御器がピンを駆動 | `/servo_pwm/pulses_us`、`/servo_pwm/joint_states` | 1500 us → 0 rad |
| クワドラチャエンコーダ | `/joint_states` の `JointState` | ロジックアナライザで GPIO 6-9 | cpr=1000 で 1.57 rad → 約 250 カウント |

### 数値での確認

```bash
ros2 topic hz /hokuyo_cloud2          # 配信レート
ros2 topic echo --once /hokuyo_cloud2 --no-arr   # header・width・fields
```

### 目視での確認（LiDAR）

YVT-35LX には、正常系を立ち上げて RViz で表示し続けるデモスクリプトが
ある（E2E はオラクルの判定と同時に終了してしまうため別に用意している）。

```bash
bash ros2_hils_bridge/tools/run_yvt35lx_demo.sh   # Ctrl-C か RViz を閉じると停止
```

故障注入は含まない。動かしたまま手で故障を入れたい場合のコマンドは
起動時のバナーに表示される。内蔵シーンにノイズが無いため、デモでは
エミュレータのセンサノイズ（距離σ 20 mm、無反射 1 %）を有効にしている。
シミュレータ側のノイズと二重に乗らないよう、既定ではオフ。

他のセンサ、または RViz を自分で設定する場合は次のとおり。

```bash
rviz2
# Global Options -> Fixed Frame: 点群のフレーム（下記）
# Add -> By topic -> <トピック> -> PointCloud2
# PointCloud2 -> Color Transformer: Intensity
```

Fixed Frame が点群のフレームと一致しないと何も表示されない。

```bash
ros2 topic echo --once --field header.frame_id /hokuyo_cloud2
```

`urg3d_node2` の既定は `hokuyo3d`（`frame_id` パラメータ）、手順書に
記載の `velodyne_driver` 起動コマンドでは `velodyne`。

コンテナから RViz を出す場合は X ソケットの受け渡しが要る。
`docker/launch_docker.sh` は既にその設定をしているので:

```bash
bash docker/launch_docker.sh
# コンテナ内:
source /opt/ros/jazzy/setup.bash && source ~/colcon_ws/install/setup.bash && rviz2
```

自前のイメージを使う場合、本リポジトリのイメージは ENTRYPOINT が `bash`
なのでコマンドはそれ経由で渡す（WSL/WSLg の例）:

```bash
docker run -it --rm --net=host \
  -e DISPLAY -e WAYLAND_DISPLAY -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg \
  --entrypoint bash <イメージ> -lc 'source /opt/ros/jazzy/setup.bash && rviz2'
```

**YVT-35LX の点群の見方。** 平らな壁は面ではなく、U 字の軌跡が並んで
見える。これは不具合ではなく走査パターンそのもの。ミラーが 1200 Hz で
振動し測距が 88800 点/秒なので 1 振動 = 74 点 = VSSP の 1 ライン。
1 回転（20 Hz）あたり 60 振動のうち、視野 210°/360° に入る 35 本が
計測され 35 × 74 = 2590 点になる。1 ライン内では仰角が正弦 1 周期
（中央→+35°→中央→−5°→中央）を描き、その間に方位が 6° 進むため、
縦長の正弦が視野全体に連なる。視野は水平 ±105°、垂直 −5〜+35° で、
下ではなく上を向いている。10 m の壁・2.5 m の天井・直径 0.5 m の柱を
入力したデモでは、方位 −105.0〜+105.0°、仰角 −4.8〜35.0° の点群が
復元される。

### 自動合否判定

LiDAR については、一連の起動から故障注入・試験オラクルによる判定までを
1 コマンドで行う回帰も用意している（詳細は
[動作確認手順書](docs/hils_verification_guide.md)と `ros2_hils_bridge/tools/`）。

YVT-35LX はハードウェアも 2 コンテナ構成も不要なので、一連の流れを
最も手軽に確認できる。

```bash
bash docker/build_docker_image.sh    # 初回のみ。urg3d_node2 を含むイメージ
bash docker/launch_docker.sh
# コンテナ内:
cd ~/colcon_ws && colcon build --packages-up-to hils_bringup \
  hils_bridge_lidar_hokuyo_yvt35lx urg3d_node2 && source install/setup.bash
bash src/ros2_hils_bridge/tools/run_yvt35lx_e2e.sh   # 終了コード 0 = 全期待条件 PASS
```

## ドキュメント

- [アーキテクチャ設計](docs/ros_hils_architecture.md)
- [部品リスト (BOM)](docs/hils_verification_bom.md)
- [拡張ロードマップ](docs/hils_expansion_roadmap.md)
- [動作確認手順書](docs/hils_verification_guide.md)

## ライセンス

MIT
