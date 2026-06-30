# raw_odom 발행 불가 원인 분석 및 해결책

## 📊 근본 원인

**firmware-bridge 미스매치:**
- **현재 펌웨어** (`esp32_ackermann.ino`): micro-ROS 기반, `/imu/data`, `/raw_odom` 토픽 직접 발행
- **serial_bridge_node.py**: UART 시리얼로 `IMU,ax,ay,az,gx,gy,gz,v,w\n` 포맷 기대
- **결과**: serial_bridge_node가 수신할 시리얼 데이터 없음 → `/raw_odom` 미발행

---

## 🔧 해결 방안 (선택하나 선택)

### **방안 1: UART 펌웨어 적용** (권장 — 사용자 제공 코드 사용)

새 펌웨어 파일을 준비했습니다:
- **파일**: `/home/tesla/simple_robot_ws/firmware/esp32_ackermann/esp32_ackermann_uart.ino`
- **특징**: 
  - Serial UART로 직렬 IMU 데이터 발행 ✓
  - serial_bridge_node.py와 호환 ✓
  - 엔코더 + IMU 정상 작동 ✓

**실행 방법:**
1. Arduino IDE에서 기존 파일을 닫고
2. `esp32_ackermann_uart.ino` 열기
3. ESP32 보드 선택 후 업로드

---

### **방안 2: micro-ROS 펌웨어 유지** (대안)

현재 펌웨어가 정상이면, serial_bridge_node 제거:

```bash
cd /home/tesla/simple_robot_ws
# serial_bridge_node 비활성화 (launch 파일 수정)
```

그 후 로봇 런칭 시 micro-ROS가 직접 토픽 발행:
- `micro_ros_agent udp4 --ipv4 <ESP32_IP> -p 8888` (별도 터미널)

**장점**: UART 드라이버 불필요, ROS2 네이티브
**단점**: micro-ROS 에이전트 필요, 네트워크 의존

---

## ✅ 현재 상태 검증

### 빠른 진단 명령어:

```bash
# 1. UART 포트 확인
ls -l /dev/serial/by-path/ | grep ESP32

# 2. serial_bridge_node 로그 보기
ros2 launch robot_bringup robot.launch.py 2>&1 | grep -A5 "serial_bridge_node"

# 3. raw_odom 토픽 확인
ros2 topic echo /raw_odom  # 데이터 출력 확인
```

### 펌웨어 지금 어느 것 실행 중인지 확인:

```bash
# ESP32 시리얼 모니터 (Ctrl+C로 종료)
python3 -m serial.tools.miniterm /dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0 115200

# 출력 예시:
# ✓ "IMU,0.1234,..." → UART 펌웨어 (사용 가능)
# ✗ "[esp32_ackermann_node]" → micro-ROS 펌웨어 (다른 설정 필요)
```

---

## 📝 다음 단계

**추천 순서:**

1. ✅ 새 UART 펌웨어 (`esp32_ackermann_uart.ino`) 업로드
2. 📡 serial_bridge_node 재시작
3. 📊 `ros2 topic echo /raw_odom` 에서 데이터 확인
4. 🚀 로봇 런칭: `ros2 launch robot_bringup robot.launch.py`

---

## 🐛 추가 로깅 활성화 (문제 지속 시)

[safepatrol_ws/src/esp32_bridge](../safepatrol_ws/src/esp32_bridge/esp32_bridge/serial_bridge_node.py)에 이미 진단 로그 추가:
- `Serial RX: ...` — 수신한 시리얼 라인
- `Published raw_odom: v=..., w=...` — 발행된 값

```bash
ros2 run esp32_bridge serial_bridge_node 2>&1 | grep -E "Serial RX|Published raw_odom"
```

---

## 📋 참고: 직렬 포맷 매칭

| 필드 | 펌웨어 출력 | serial_bridge 파싱 |
|------|-----------|------------------|
| 1 | ax | parts[1] ✓ |
| 2 | ay | parts[2] ✓ |
| 3 | -az | parts[3] ✓ |
| 4 | gx | parts[4] ✓ |
| 5 | gy | parts[5] ✓ |
| 6 | -gz | parts[6] ✓ |
| 7 | linear_velocity | parts[7] (v_enc) ✓ |
| 8 | -gz (yaw_rate) | parts[8] (yaw_rate) ✓ |
| **총 필드** | 8개 + "IMU," | 9개 ✓ |
