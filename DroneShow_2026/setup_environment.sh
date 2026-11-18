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
pip3 install "numpy<2.0.0" pymavlink mavproxy opencv-python matplotlib pygame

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

# 4. ArduPilot (SITL) の確認とセットアップ (安定版 Copter-4.5 ブランチ指定・途中再開対応)
echo -e "\n${YELLOW}[STEP 4/5] ArduPilot SITL (ドローン頭脳) の確認...${NC}"
ARDUPILOT_DIR="${HOME}/ardupilot"

if [ -f "${ARDUPILOT_DIR}/build/sitl/bin/arducopter" ]; then
    echo -e "${GREEN}ArduPilot SITL バイナリは既にビルド済みです。スキップします。${NC}"
else
    if [ ! -d "${ARDUPILOT_DIR}/.git" ]; then
        echo "ArduPilot リポジトリをクローン中 (Copter-4.5 安定版)..."
        cd "${HOME}"
        rm -rf "${ARDUPILOT_DIR}"
        git clone --recurse-submodules --branch Copter-4.5 https://github.com/ArduPilot/ardupilot.git
    else
        echo "ArduPilot ディレクトリが存在します。サブモジュールを確認・更新中..."
        cd "${ARDUPILOT_DIR}"
        git submodule update --init --recursive
    fi

    cd "${ARDUPILOT_DIR}"
    echo "必要前提パッケージの確認 (既に導入済みなら即完了します)..."
    Tools/environment_install/install-prereqs-ubuntu.sh -y
    . "${HOME}/.profile" || true

    echo "ArduCopter SITL をビルド中..."
    ./waf configure --board sitl
    ./waf copter
    echo -e "${GREEN}ArduPilot SITL のビルドが完了しました。${NC}"
fi

# 5. ardupilot_gazebo プラグインの確認とシステムインストール (二重ビルド防止)
echo -e "\n${YELLOW}[STEP 5/5] ardupilot_gazebo プラグインの確認...${NC}"
GZ_PLUGIN_DIR="${HOME}/ardupilot_gazebo"

if [ -f "/usr/local/lib/ardupilot_gazebo/libArduPilotPlugin.so" ]; then
    echo -e "${GREEN}ardupilot_gazebo プラグインは既に /usr/local/lib にインストール済みです。スキップします。${NC}"
else
    if [ ! -d "${GZ_PLUGIN_DIR}/.git" ]; then
        echo "ardupilot_gazebo をクローン中..."
        cd "${HOME}"
        rm -rf "${GZ_PLUGIN_DIR}"
        git clone https://github.com/ArduPilot/ardupilot_gazebo.git
    else
        echo "ardupilot_gazebo リポジトリは既に存在します。"
    fi

    cd "${GZ_PLUGIN_DIR}"
    mkdir -p build && cd build
    if [ ! -f "Makefile" ]; then
        cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
    fi
    make -j$(nproc)
    sudo make install
    echo -e "${GREEN}ardupilot_gazebo のビルドとインストールが完了しました。${NC}"
fi

echo -e "\n${BLUE}==========================================================${NC}"
echo -e "${GREEN}  すべてのセットアップが完了しました！${NC}"
echo -e "${BLUE}==========================================================${NC}"
echo -e "次のステップ:"
echo -e "1. シミュレーション起動: cd ~/ntm_drone_sim/scripts && ./start_sitl_gazebo.sh --gui"
echo -e "2. 別ターミナルでテスト飛行: cd ~/ntm_drone_sim/scripts && python3 ntm_flight.py"
echo -e "詳細はリポジトリの TUTORIAL_SIMULATION_GUIDE.md をご覧ください。\n"
