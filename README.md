# ROS 2 Decentralized Chat Application

A real-time, terminal-based chat application built with ROS 2 (`rclpy`), implementing both **Topic-based Pub/Sub** and **Service-based Client/Server** architectures.

---

## 🚀 Features

### Core Chat Architecture (Tier 1 Base)
* **Decentralized Multi-User System:** Operates on a shared ROS 2 topic (`chat_room`) without a single point of failure.
* **Active User Detection:** Automatically tracks nodes joining and leaving the network.
* **Dynamic Color-Coded Names:** Hashes usernames deterministically to distinct ANSI terminal colors.
* **Real-Time Timestamps:** Right-aligned timestamps `[HH:MM:SS]` formatted automatically according to terminal width.

### Private Messaging (Tier 2 Bonus)
* **Point-to-Point Whisper Service:** Uses dedicated ROS 2 Services (`/whisper/<username>`) via custom `Whisper.srv`.
* **Direct Communication:** Whisper messages bypass the public topic completely, delivering private 1-on-1 messages.

### Terminal Stability
* **Fixed Header Layout:** Employs POSIX ANSI control sequences (`\033[2J\033[H`) to clear and position the cursor, preventing header flickering or layout shifts.

---

## ⌨️ Command Reference

| Command | Syntax | Description |
| :--- | :--- | :--- |
| **`/whisper`** | `/whisper <target_user> <message>` | Send a private message via dedicated ROS Service. |
| **`/history`** | `/history <number>` | Adjust the number of displayed recent messages (e.g. `/history 15`). |
| **`/clear`** | `/clear` | Clear the current terminal buffer and reset the chat window. |
| **`/help`** | `/help` | Print the command reference guide. |
| **`/exit`** | `/exit` | Notify other peers and gracefully shutdown the node. |

---

## 🛠️ Build & Setup Instructions

### 1. Prerequisites
* ROS 2 (Humble / Iron / Jazzy)
* Python 3 with `rclpy`

### 2. Build Interfaces and Package
```bash
cd ~/ros2_ws
colcon build --packages-select custom_msgs assignment1
source install/setup.bash
```

### 3. Running the chat
Open multiple terminal windows and run:
```bash
ros2 run assignment1 chat
```
