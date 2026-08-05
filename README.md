# ros2-camera-vision

Raspberry Pi 4B のUSBカメラ映像を、Wi-Fi越しにPC(WSL2)へストリーミングし、リアルタイム画像認識(顔検出 / YOLO物体検出)を行う **ROS 2 Humble** 学習プロジェクトです。

ROS 2の学習を目的に、座学 → シミュレーション入力での開発 → 実機接続 → 分散処理 → エッジ実行の負荷比較まで、段階的に構築・実測しました。

## システム構成

```
[Raspberry Pi 4B 8GB]                    [開発PC (WSL2 Ubuntu 22.04)]
 Ubuntu Server 22.04 / ROS 2 Humble       ROS 2 Humble
 ┌───────────────┐                        ┌──────────────────────────────┐
 │ usb_cam ノード │─ /image_raw/compressed ─▶ decompressor (自作)          │
 │ (USBカメラ)    │   JPEG 0.67MB/s (Wi-Fi)  │    │ /image_decompressed    │
 └───────────────┘   ※raw比 約1/41          │    ├─▶ face_detector (自作)  │
                                            │    ├─▶ object_detector (自作/YOLO)
                                            │    │      │ /detections       │
                                            │    │      ▼                   │
                                            │    └─▶ detection_monitor (自作)│
                                            │       person検出→スナップショット保存
                                            └──────────────────────────────┘
```

- ノード間はDDSにより**自動発見・直接通信**(中央サーバーなし)
- 入力トピックはパラメータ化してあり、**実カメラ⇔テスト画像をコード無変更で切替**可能

## エビデンス(実機での動作結果)

Piカメラのライブ映像を、WSL側の自作・顔検出ノードが処理(注釈オーバーレイ):

![live annotated](docs/evidence/result_pi_live_annotated.png)

YOLO物体検出+イベント発火時の自動保存スナップショット(person×5 + sports ball 0.94):

![detection event](docs/evidence/result_detection_event.png)

エッジ検出ノードの出力:

![edges](docs/evidence/result_edges.png)

※ 人物入りのテスト画像はOpenCV公式サンプル(`samples/data/messi5.jpg`)を使用。

## 実測値

| 項目 | 結果 |
|---|---|
| Piカメラ配信 | 640×480 / 29.95fps(`usb_cam`, MJPG→RGB変換) |
| Wi-Fi帯域(raw) | 27.48 MB/s |
| Wi-Fi帯域(compressed) | **0.67 MB/s(約1/41)**・fps低下なし |
| WSL側 顔検出+エッジ検出 | 約30fps(入力と同レート) |
| WSL側 YOLOv4-tiny | **21.6fps** |
| **Pi単体** YOLOv4-tiny | **0.9fps**(CPU 3.3コア占有・86°C到達) |

→ 結論: Pi 4BでのCPU推論は実用外。**「エッジは軽量転送、推論はPC/サーバー」構成の妥当性を実証**。

## ノード一覧

| ノード | 役割 | 主なパラメータ |
|---|---|---|
| `edge_detector` | Canny輪郭抽出 → `/image_edges` | `input_topic` |
| `face_detector` | Haar顔検出 → `/image_annotated`, `/face_count` | `input_topic`, `min_face_size` |
| `object_detector` | YOLOv4-tiny(COCO 80クラス)→ `/image_detections`, `/detections` | `input_topic`, `model_dir`, `conf_threshold` |
| `detection_monitor` | 対象クラス検出時にイベント配信+スナップショット保存 | `watch_class`, `cooldown_sec`, `save_dir` |
| `decompressor` | JPEG圧縮トピック → 生画像(帯域約1/41) | `input_topic`, `output_topic` |
| `file_image_publisher` | 静止画をカメラ代わりに繰り返し配信(実機なし開発用) | `image_path`, `rate_hz` |
| `auto_explorer` | **完全自動探索**: SLAM地図からフロンティア近くの安全な床を自己選定→Nav2で走行→地図の成長停止を自己判定→自動保存(要: Nav2+slam_toolbox稼働) | `max_goals`, `min_growth`, `dry_limit`, `sweep_speed`, `clearance_cells`, `map_save_name` |
| `launch/vision.launch.py` | 検出ノード一括起動 | `input_topic` |

## セットアップ

### 前提

- ROS 2 Humble(PC: `ros-humble-desktop` / Pi: `ros-humble-ros-base`)
- Pi側: `ros-humble-usb-cam` `ros-humble-image-transport-plugins`
- PC側: `python3-opencv`, `cv_bridge`(desktopに同梱)

### ビルド

```bash
cd ~/ros2_ws/src
git clone https://github.com/masumi82/ros2-camera-vision.git camera_vision
cd ~/ros2_ws && colcon build --packages-select camera_vision
source install/setup.bash
```

### YOLOモデルの配置(.weightsはリポジトリ非同梱・24MB)

```bash
mkdir -p ~/ros2_ws/models && cd ~/ros2_ws/models
curl -LO https://raw.githubusercontent.com/AlexeyAB/darknet/master/cfg/yolov4-tiny.cfg
curl -LO https://raw.githubusercontent.com/AlexeyAB/darknet/master/data/coco.names
curl -LO https://github.com/AlexeyAB/darknet/releases/download/darknet_yolo_v4_pre/yolov4-tiny.weights
```

## 使い方

### 実機なしで試す(テスト画像)

```bash
# ターミナル1: 静止画をカメラ代わりに配信
ros2 run camera_vision file_image_publisher --ros-args -p image_path:=/path/to/photo.jpg
# ターミナル2: 検出パイプライン
ros2 launch camera_vision vision.launch.py
# ターミナル3: 表示
ros2 run rqt_image_view rqt_image_view   # /image_annotated を選択
```

### 実機フルパイプライン(Pi + PC)

```bash
# Pi側
ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0 -p pixel_format:=mjpeg2rgb -p image_width:=640 -p image_height:=480

# PC側(compressed経由・帯域1/41)
ros2 run camera_vision decompressor
ros2 run camera_vision object_detector --ros-args -p input_topic:=/image_decompressed
ros2 run camera_vision detection_monitor   # person検出でスナップショット保存
ros2 run rqt_image_view rqt_image_view     # /image_detections を選択
```

### スタンドアロン運用(Piを自立した見守りロボットにする)

PCなしでPi単体で完結する構成(`robot.launch.py`)。カメラ→顔検出→イベント記録をすべてPi上で実行し、systemdで**電源ONだけで自動起動**します。YOLOはPi 4Bには重い(実測0.9fps)ため、Pi単体では軽量なHaar顔検出を採用しています。

```bash
# Pi上で(手動起動の場合)
ros2 launch camera_vision robot.launch.py
# 顔を検出すると ~/robot_events/ にスナップショットが自動保存される
```

ブート時自動起動(systemd)の例:

```ini
# /etc/systemd/system/robot-vision.service
[Unit]
Description=Camera vision watch robot (ROS 2 standalone pipeline)
After=network-online.target

[Service]
Type=simple
User=<あなたのユーザー名>
ExecStart=/bin/bash -c "source /opt/ros/humble/setup.bash && source /home/<ユーザー名>/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=0 && exec ros2 launch camera_vision robot.launch.py"
Restart=on-failure
RestartSec=10

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload && sudo systemctl enable --now robot-vision.service
```

実測: 再起動→約1分でログイン不要・全自動で稼働再開(カメラ15fps、Haar顔検出約12fps)。※連続稼働で80°C超になるため**ヒートシンク/ファン推奨**。

### シミュレーションでの完全自動地図作成(TurtleBot3 + Gazebo)

Gazebo上のTurtleBot3で「指示なしで家の地図を作る」デモ。SLAM同時実行のNav2を立ち上げた後、1コマンドで探索から保存まで全自動:

```bash
# 前提: turtlebot3_gazebo のワールド + nav2_bringup slam:=True が稼働中
ros2 run camera_vision auto_explorer --ros-args -p use_sim_time:=true \
  -p min_growth:=60 -p dry_limit:=3
```

動作: 起動時にその場で1回転して周囲を地図化(ロボット掃除機と同じ)→ 未知領域との境界付近の安全な床を自己選定して走行を繰り返し → 「もう地図が成長しない」と自己判定 → 地図を自動保存。到達失敗地点はブラックリスト化し、完成判定は実際に成功した走行のみでカウントする。

## ハマりどころ(実際に踏んだ罠と解決)

詳細は [docs/ros2-guide.html](docs/ros2-guide.html)(学習ハンドブック・図解付き)参照。

1. **MJPG専用USBカメラ**: `v4l2_camera` はMJPGを変換できずクラッシュ → `usb_cam` + `pixel_format:=mjpeg2rgb` で解決
2. **WSL2⇔実機のDDS疎通**: ①`.wslconfig` に `networkingMode=mirrored` ②Hyper-VファイアウォールでUDP 7400-7500を許可 ③Fast DDSプロファイルでLAN側NICに限定+実機を初期ピア指定([config/fastdds_wsl.xml](config/fastdds_wsl.xml)、IPは環境に合わせ変更)
3. **Fast DDS XMLは要素順に厳格**(XSD順厳守)。SHM無効+マルチキャスト制限のみだとローカル通信まで壊れる
4. **`maxInitialPeersRange` 既定値4の罠**: 常駐ノードが増えると新規ノードのローカル発見が失敗 → 32に拡大
5. **古いros2デーモンの残存**: ネットワーク構成変更「前」に起動したデーモンがCLIをハングさせる → `pkill -f _ros2_daemon` して再起動
6. **python3既定バージョン**: deadsnakes等で3.11が既定になっているとHumble(3.10前提)が壊れる

## License

Apache License 2.0

## Acknowledgements

- [ros-drivers/usb_cam](https://github.com/ros-drivers/usb_cam)
- [AlexeyAB/darknet](https://github.com/AlexeyAB/darknet)(YOLOv4-tiny)
- テスト画像: [OpenCV samples](https://github.com/opencv/opencv/tree/4.x/samples/data)
