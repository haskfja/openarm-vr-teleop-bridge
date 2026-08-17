#!/bin/bash
# CAN 接口配置脚本
# 用法: bash setup_can.sh
# 依赖: conda (robodev), openarm-can-configure-socketcan

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

echo ""
echo -e "${CYAN}╔══════════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║     OpenArm CAN 接口配置 v1.0                    ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════════╝${NC}"
echo ""

# 检查 root 权限
if [ "$EUID" -ne 0 ]; then
    echo -e "${YELLOW}需要 sudo 权限配置 CAN 接口...${NC}"
    echo ""
fi

# 激活 conda 环境
eval "$(conda shell.bash hook)" 2>/dev/null
conda activate robodev 2>/dev/null

# 检查工具是否存在
if ! command -v openarm-can-configure-socketcan &>/dev/null; then
    echo -e "${RED}✗ openarm-can-configure-socketcan 未安装${NC}"
    echo "  请先安装："
    echo "    sudo apt install -y software-properties-common"
    echo "    sudo add-apt-repository -y ppa:openarm/main"
    echo "    sudo apt update"
    echo "    sudo apt install -y libopenarm-can-dev openarm-can-utils"
    exit 1
fi

echo -e "${GREEN}✓ openarm-can-configure-socketcan 已就绪${NC}"
echo ""

# 配置 CAN0 (右臂)
echo -e "${YELLOW}配置 CAN0 (右臂)...${NC}"
if sudo openarm-can-configure-socketcan can0 -fd 2>&1; then
    echo -e "  ${GREEN}✓${NC} CAN0 配置成功"
else
    echo -e "  ${RED}✗${NC} CAN0 配置失败"
fi
echo ""

# 配置 CAN1 (左臂)
echo -e "${YELLOW}配置 CAN1 (左臂)...${NC}"
if sudo openarm-can-configure-socketcan can1 -fd 2>&1; then
    echo -e "  ${GREEN}✓${NC} CAN1 配置成功"
else
    echo -e "  ${RED}✗${NC} CAN1 配置失败"
fi
echo ""

# 显示结果
echo -e "${CYAN}═══════════════════════════════════════════════════${NC}"
echo -e "  CAN 接口状态"
echo -e "${CYAN}═══════════════════════════════════════════════════${NC}"
for can in can0 can1; do
    if ip link show $can &>/dev/null; then
        STATE=$(ip link show $can | grep -o "state [A-Z]*" | awk '{print $2}')
        if [ "$STATE" = "UP" ]; then
            echo -e "  ${GREEN}✓${NC} $can: $STATE"
        else
            echo -e "  ${RED}✗${NC} $can: $STATE"
        fi
    else
        echo -e "  ${RED}✗${NC} $can: 不存在"
    fi
done
echo ""

# 后续步骤
echo -e "${CYAN}下一步：${NC}"
echo "  1. 运行诊断: bash check_robot_status.sh"
echo "  2. 启动你本机 OpenArm bringup 工作空间"
echo "                   source install/setup.bash"
echo "                   ros2 launch openarm_bringup openarm.bimanual.launch.py arm_type:=v10 use_fake_hardware:=false"
echo ""
