#!/bin/bash
# ==============================================================================
# setup_environment.sh — NTM Drone Simulation Setup Script for Beginners
# 東京理科大学 宇宙クラブ ドローンプロジェクト
# ==============================================================================

set -euo pipefail

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}==========================================================${NC}"
echo -e "${BLUE}  NTM Drone Simulation 環境セットアップスクリプト${NC}"
echo -e "${BLUE}  対象: Ubuntu 22.04 LTS (WSL2推奨)${NC}"
echo -e "${BLUE}==========================================================${NC}"

# 1. 基本パッケージの確認とインストール
echo -e "\n${YELLOW}[STEP 1/5] 基本パッケージのインストールと更新...${NC}"
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    curl \
    wget \
    python3 \
    python3-pip \
    python3-dev \
    pkg-config \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev

# 2. Pythonライブラリのインストール
echo -e "\n${YELLOW}[STEP 2/5] Python MAVLink・シミュレーション関連ライブラリのインストール...${NC}"
pip3 install --upgrade pip
pip3 install pymavlink mavproxy numpy opencv-python matplotlib pygame

# 3. Gazebo Harmonicのインストール確認
echo -e "\n${YELLOW}[STEP 3/5] Gazebo Harmonic (3D物理シミュレータ) の確認...${NC}"
if ! command -v gz &> /dev/null; then
    echo "Gazebo が見つかりません。公式リポジトリから Harmonic をインストールします..."
    sudo apt-get install -y lsb-release gnupg
    sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
    sudo apt-get update
    sudo apt-get install -y gz-harmonic
    echo -e "${GREEN}Gazebo Harmonic のインストールが完了しました。${NC}"
else
    echo -e "${GREEN}Gazebo は既にインストールされています。${NC}"
fi

# 4. ArduPilot (SITL) の確認とセットアップ
echo -e "\n${YELLOW}[STEP 4/5] ArduPilot SITL (ドローン頭脳) の確認...${NC}"
ARDUPILOT_DIR="${HOME}/ardupilot"
if [ ! -d "${ARDUPILOT_DIR}" ]; then
    echo "ArduPilot リポジトリをクローンしてセットアップします (時間がかかります)..."
    cd "${HOME}"
    git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
    cd "${ARDUPILOT_DIR}"
    Tools/environment_install/install-prereqs-ubuntu.sh -y
    . "${HOME}/.profile" || true
    ./waf configure --board sitl
    ./waf copter
    echo -e "${GREEN}ArduPilot SITL のビルドが完了しました。${NC}"
else
    echo -e "${GREEN}ArduPilot ディレクトリが存在します: ${ARDUPILOT_DIR}${NC}"
    if [ ! -f "${ARDUPILOT_DIR}/build/sitl/bin/arducopter" ]; then
        echo "ArduCopter バイナリをビルド中..."
        cd "${ARDUPILOT_DIR}"
        ./waf configure --board sitl
        ./waf copter
    fi
fi

# 5. ardupilot_gazebo プラグインの確認
echo -e "\n${YELLOW}[STEP 5/5] ardupilot_gazebo プラグインの確認...${NC}"
GZ_PLUGIN_DIR="${HOME}/ardupilot_gazebo"
if [ ! -d "${GZ_PLUGIN_DIR}" ]; then
    echo "ardupilot_gazebo をクローンしてビルドします..."
    cd "${HOME}"
    git clone https://github.com/ArduPilot/ardupilot_gazebo.git
    cd "${GZ_PLUGIN_DIR}"
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
    make -j$(nproc)
    echo -e "${GREEN}ardupilot_gazebo のビルドが完了しました。${NC}"
else
    echo -e "${GREEN}ardupilot_gazebo ディレクトリが存在します: ${GZ_PLUGIN_DIR}${NC}"
    if [ ! -f "${GZ_PLUGIN_DIR}/build/libArduPilotPlugin.so" ]; then
        cd "${GZ_PLUGIN_DIR}"
        mkdir -p build && cd build
        cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
        make -j$(nproc)
    fi
fi

echo -e "\n${BLUE}==========================================================${NC}"
echo -e "${GREEN}  すべてのセットアップが完了しました！${NC}"
echo -e "${BLUE}==========================================================${NC}"
echo -e "次のステップ:"
echo -e "1. シミュレーション起動: cd ~/ntm_drone_sim/scripts && ./start_sitl_gazebo.sh --gui"
echo -e "2. 別ターミナルでテスト飛行: cd ~/ntm_drone_sim/scripts && python3 ntm_flight.py"
echo -e "詳細はリポジトリの TUTORIAL_SIMULATION_GUIDE.md をご覧ください。\n"
