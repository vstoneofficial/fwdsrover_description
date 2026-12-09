# 4WDSローバーの3Dモデルのパッケージ

<p align="center">
  <img src="./images/fwdsrover_description.png" width="500" />
</p>

ROS 2 Jazzy / Gazebo Harmonic向けの、`x40a`、`x120a`、`x120a_lb`のモデルです。
3機種とも前方が+X、左が+Y、上が+Zです。`base_footprint`と`base_link`の向きは一致します。

## 準備

ROS 2 Jazzy（Ubuntu 24.04）の環境を読み込んだ端末で、ワークスペースの `src` フォルダーに移動してください。

`fwdsrover_description` のJazzy版がサブモジュールなどで取得済みの場合は、そのパッケージを使用してください。モデル単体で使用し、本パッケージが未取得の場合は、次のコマンドでクローンしてください。

```bash
git clone -b "$ROS_DISTRO" https://github.com/vstoneofficial/fwdsrover_description.git
```

`vs_rover_options_description` が未取得の場合は、同じ `src` フォルダーにクローンしてください。詳細は [vs_rover_options_description](https://github.com/vstoneofficial/vs_rover_options_description) を参照してください。

```bash
git clone -b "$ROS_DISTRO" https://github.com/vstoneofficial/vs_rover_options_description.git
```

ワークスペースのルートでビルドし、環境を読み込んでください。別の端末から起動する場合も、起動前にワークスペースの `install/setup.bash` を読み込んでください。

```bash
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y
colcon build --symlink-install --packages-select vs_rover_options_description fwdsrover_description
source install/setup.bash
```

1. 対応するオプション
   - LRF TG30（3機種の前後）
   - バンパー、カメラステー、RealSense D435i（`x40a`のみ）

2. 使用する機種のXacro冒頭にある`enable_tg30`などを`true`または`false`に変更してください。
   - [x40a.xacro](./urdf/x40a.xacro)
   - [x120a.xacro](./urdf/x120a.xacro)
   - [x120a_lb.xacro](./urdf/x120a_lb.xacro)

D435iを有効にするとカメラステーも付きます。`x120a`／`x120a_lb`用のバンパー・カメラステーは未提供です。
バンパーは形状と可動関節のモデルで、接触検出トピックは含みません。

## 構成

- `urdf/`：各台車のXacro、サスペンション・アクチュエータの設定
- `meshes/`：3Dモデル
- `launch/`：RViz表示とGazebo起動
- `rviz/`：RVizの表示設定
- `params/`：走行指令を各車輪へ伝える補助ノード
- `worlds/`：Gazeboの床面・照明

## RViz上の可視化

`rover:=`で機種を切り替えます。省略すると`x40a`を表示します。

```bash
ros2 launch fwdsrover_description display.launch.py rover:=x40a
```

```bash
ros2 launch fwdsrover_description display.launch.py rover:=x120a
```

```bash
ros2 launch fwdsrover_description display.launch.py rover:=x120a_lb
```

## Gazeboでのシミュレーション

同じように`rover:=`で機種を選べます。

```bash
ros2 launch fwdsrover_description gazebo.launch.py rover:=x40a
```

別のターミナルでワークスペースを読み込み、走行指令を送ります。

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 topic pub --once /rover_twist geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
```

停止するときは、速度を0にします。

```bash
ros2 topic pub --once /rover_twist geometry_msgs/msg/Twist '{}'
```

台車の設定はURDF/Xacroを直接編集してください。外部の物理パラメータ上書きは使用しません。
