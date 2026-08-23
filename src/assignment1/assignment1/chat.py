import os
import sys
import threading
import time
from datetime import datetime
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from custom_msgs.msg import ChatMessage
from custom_msgs.srv import Whisper

# ANSI color codes for terminal styling (Tier 1 Bonus)
COLORS = [
    '\033[91m',  # Red
    '\033[92m',  # Green
    '\033[93m',  # Yellow
    '\033[94m',  # Blue
    '\033[95m',  # Magenta
    '\033[96m',  # Cyan
]
RESET = '\033[0m'
BOLD = '\033[1m'
ITALIC = '\033[3m'
GRAY = '\033[90m'
CLEAR_SCREEN = '\033[2J\033[H'  # POSIX ANSI escape code to clear and reset cursor position


class ChatNode(Node):
    def __init__(self, username):
        # Sanitize username for ROS 2 node naming conventions
        safe_nodename = "".join(c for c in username if c.isalnum() or c == '_')
        super().__init__(f'chat_{safe_nodename}')
        
        self.username = username
        self.all_messages = []      # Holds complete chat history
        self.display_limit = 10     # Default display limit set to 10 messages
        self.known_users = set([username])  # Initially only contains oneself
        self.cb_group = ReentrantCallbackGroup()

        # Public topic publisher and subscriber
        self.publisher_ = self.create_publisher(ChatMessage, 'chat_room', 10)
        self.subscription_ = self.create_subscription(
            ChatMessage,
            'chat_room',
            self.listener_callback,
            10,
            callback_group=self.cb_group
        )

        # Service Server for point-to-point private messaging (Tier 2 Bonus)
        self.srv = self.create_service(
            Whisper,
            f'/whisper/{self.username}',
            self.whisper_callback,
            callback_group=self.cb_group
        )

        # Draw initial screen immediately
        self.redraw_screen()

        # Broadcast join notification upon entering the room
        self.publish_message(f"--- {self.username} joined the chat ---")

    def get_user_color(self, name):
        """Map usernames deterministically to ANSI terminal colors."""
        color_idx = abs(hash(name)) % len(COLORS)
        return COLORS[color_idx]

    def format_line_with_timestamp(self, left_text, raw_left_len, timestamp_str):
        """Format a line with message content on the left and timestamp right-aligned."""
        try:
            term_width = os.get_terminal_size().columns
        except OSError:
            term_width = 80

        time_tag = f"[{timestamp_str}]"
        spaces_needed = term_width - raw_left_len - len(time_tag) - 1

        if spaces_needed < 1:
            spaces_needed = 1

        return f"{left_text}{' ' * spaces_needed}{GRAY}{time_tag}{RESET}"

    def redraw_screen(self):
        """Redraw header and message history with right-aligned timestamps."""
        sys.stdout.write(CLEAR_SCREEN)
        
        user_color = self.get_user_color(self.username)
        print(f"{BOLD}=== ROS 2 DECENTRALIZED CHAT ROOM ==={RESET}")
        print(f"Logged in as: {user_color}{self.username}{RESET}")
        print(f"Active users detected: {', '.join(sorted(self.known_users))}")
        print(f"{ITALIC}Type /help for commands | Displaying last {self.display_limit} msgs{RESET}")
        print("-" * 55)

        # Slice the message history based on the current display limit
        msgs_to_show = self.all_messages[-self.display_limit:] if self.display_limit > 0 else []

        for item in msgs_to_show:
            mtype = item[0]
            if mtype == 'public':
                _, sender, text, ts = item
                color = self.get_user_color(sender)
                left_display = f"{color}{BOLD}[{sender}]{RESET}: {text}"
                raw_len = len(f"[{sender}]: {text}")
                print(self.format_line_with_timestamp(left_display, raw_len, ts))
            elif mtype == 'dm_recv':
                _, sender, text, ts = item
                color = self.get_user_color(sender)
                left_display = f"{BOLD}\033[95m[DM From {color}{sender}\033[95m]{RESET}: {ITALIC}{text}{RESET}"
                raw_len = len(f"[DM From {sender}]: {text}")
                print(self.format_line_with_timestamp(left_display, raw_len, ts))
            elif mtype == 'dm_sent':
                _, target, text, ts = item
                color = self.get_user_color(target)
                left_display = f"{BOLD}\033[95m[DM To {color}{target}\033[95m]{RESET}: {ITALIC}{text}{RESET}"
                raw_len = len(f"[DM To {target}]: {text}")
                print(self.format_line_with_timestamp(left_display, raw_len, ts))

        print("-" * 55)
        sys.stdout.write("> ")
        sys.stdout.flush()

    def add_message(self, msg_tuple):
        """Append a new message with timestamp and refresh the terminal interface."""
        self.all_messages.append(msg_tuple)
        self.redraw_screen()

    def listener_callback(self, msg):
        """Handle incoming public messages and update the active user roster."""
        ts = datetime.now().strftime('%H:%M:%S')
        if msg.data.startswith("--- ") and msg.data.endswith(" left the chat ---"):
            leaving_user = msg.name
            self.known_users.discard(leaving_user)
        else:
            self.known_users.add(msg.name)

        self.add_message(('public', msg.name, msg.data, ts))

    def publish_message(self, text):
        """Publish a message payload to the shared topic."""
        msg = ChatMessage()
        msg.name = self.username
        msg.data = text
        self.publisher_.publish(msg)

    def whisper_callback(self, request, response):
        """Handle incoming private messages over the ROS 2 Service."""
        ts = datetime.now().strftime('%H:%M:%S')
        self.known_users.add(request.sender)
        self.add_message(('dm_recv', request.sender, request.message, ts))
        response.success = True
        response.response = f"Delivered to {self.username}"
        return response

    def send_whisper(self, target_user, text):
        """Send a direct service request to a specific user's whisper service safely."""
        service_name = f'/whisper/{target_user}'
        client = self.create_client(Whisper, service_name, callback_group=self.cb_group)
        
        if not client.wait_for_service(timeout_sec=1.5):
            print(f"\n{BOLD}\033[91m[Error]: User '{target_user}' is offline or not found.{RESET}")
            sys.stdout.write("> ")
            sys.stdout.flush()
            return

        req = Whisper.Request()
        req.sender = self.username
        req.message = text
        
        done_event = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _: done_event.set())
        
        if done_event.wait(timeout=2.0) and future.result() is not None:
            ts = datetime.now().strftime('%H:%M:%S')
            self.add_message(('dm_sent', target_user, text, ts))
        else:
            print(f"\n{BOLD}\033[91m[Error]: Failed to deliver private message.{RESET}")
            sys.stdout.write("> ")
            sys.stdout.flush()


def input_thread_func(node):
    """Run an asynchronous loop to capture user terminal input without blocking ROS spin."""
    while rclpy.ok():
        try:
            user_input = input()
            cmd = user_input.strip()
            if not cmd:
                continue

            # Command: /exit
            if cmd == '/exit':
                node.publish_message(f"--- {node.username} left the chat ---")
                time.sleep(0.3)  # Allow time for transmission before tearing down
                rclpy.shutdown()
                break

            # Command: /help
            elif cmd == '/help':
                print(f"\n{BOLD}Available Commands:{RESET}")
                print("  /whisper <user> <message> : Send a private message via ROS service")
                print("  /history <number>         : Adjust the number of visible messages")
                print("  /clear                    : Clear local screen and chat history")
                print("  /exit                     : Leave room and shut down the node")
                print("  /help                     : Display this help menu")
                sys.stdout.write("> ")
                sys.stdout.flush()
                continue

            # Command: /clear
            elif cmd == '/clear':
                node.all_messages.clear()
                node.redraw_screen()
                continue

            # Command: /history <n>
            elif cmd.startswith('/history'):
                parts = cmd.split(' ')
                if len(parts) >= 2 and parts[1].isdigit():
                    node.display_limit = int(parts[1])
                    node.redraw_screen()
                else:
                    print(f"\n{BOLD}\033[93mUsage: /history <number> (e.g. /history 15){RESET}")
                    sys.stdout.write("> ")
                    sys.stdout.flush()
                continue

            # Command: /whisper <user> <message>
            elif cmd.startswith('/whisper'):
                parts = cmd.split(' ', 2)
                if len(parts) >= 3:
                    target, msg = parts[1], parts[2]
                    node.send_whisper(target, msg)
                else:
                    print(f"\n{BOLD}\033[93mUsage: /whisper <username> <message>{RESET}")
                    sys.stdout.write("> ")
                    sys.stdout.flush()
                continue

            # Default: Broadcast as public message
            node.publish_message(user_input)

        except (EOFError, KeyboardInterrupt):
            break


def main(args=None):
    rclpy.init(args=args)

    username = input("Enter your username (no spaces): ").strip()
    if not username:
        username = "User"

    chat_node = ChatNode(username)

    executor = MultiThreadedExecutor()
    executor.add_node(chat_node)

    input_thread = threading.Thread(target=input_thread_func, args=(chat_node,), daemon=True)
    input_thread.start()

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        chat_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()