# ROS 2 Decentralized Chat Application — Implementation Notes

## Architecture Overview
The application is designed as a fully peer-to-peer decentralized chatroom over ROS 2 (`rclpy`), eliminating the need for a central coordinator node. It leverages a hybrid communication architecture: **Publish-Subscribe (Topics)** for multi-user broadcasting and **Client-Server (Services)** for targeted point-to-point operations.

---

## Tier 1: Decentralized Chat & Interface UX

### 1. Decentralized Discovery & Pub/Sub
* **Shared Topic (`chat_room`):** All chat nodes publish and subscribe to the `chat_room` topic using the custom `ChatMessage.msg` (`string name`, `string data`).
* **Active User Tracking:** Dynamic peer presence is handled automatically. When a node starts up, it broadcasts a join notification (`--- <user> joined the chat ---`). The subscription callback dynamically maintains a local `known_users` registry and removes peers upon receiving graceful exit signatures.
* **DDS Discovery Delay Handling:** Initial join broadcasts are deferred slightly until the DDS middleware discovery handshake settles, preventing dropped join packets.

### 2. Terminal UI Stability & ANSI Formatting
* **Flicker-Free Fixed Layout:** Terminal rendering utilizes POSIX ANSI escape sequences (`\033[2J\033[H`) to clear the viewport and reset the cursor position deterministically. This prevents header shifting and layout corruption inside small tmux panes.
* **Deterministic Name Coloring:** Usernames are hashed deterministically (`abs(hash(name)) % len(COLORS)`) to assign persistent ANSI color codes across all peer terminals without requiring manual color negotiation.
* **Responsive Right-Aligned Timestamps:** Message strings dynamically calculate the host terminal column width via `os.get_terminal_size()`, formatting timestamps `[HH:MM:SS]` flush to the right boundary.

---

## Tier 2: Point-to-Point Private Messaging (Whisper Service)

### 1. Dynamic ROS 2 Service Server
* Each node registers its own unique Service Server under the namespace `/whisper/<username>` using a custom `Whisper.srv` (`string sender`, `string message` $\rightarrow$ `bool success`, `string response`).
* Incoming whisper service requests bypass the public topic completely and are added directly to the local message buffer as formatted private messages (`[DM From <sender>]`).

### 2. Asynchronous Dispatch & Deadlock Prevention
* **Threading Architecture:** The node is orchestrated via a `MultiThreadedExecutor` with a `ReentrantCallbackGroup`, while terminal user inputs are captured on a separate dedicated daemon thread.
* **Non-Blocking Service Calls:** Standard `spin_until_future_complete` blocks when invoked on an executor that is actively spinning on another thread. To prevent thread deadlock when sending private messages, `/whisper` utilizes asynchronous client calls (`client.call_async(req)`) synchronized via `threading.Event` and future completion callbacks (`future.add_done_callback`).