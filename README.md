# D1 airbot-play Control Demo

## Environment Deployment

```bash
git clone http://git.ddt.dev:9281/wuyunzhou/airbot-environment-deployment.git
cd airbot-environment-deployment
bash install.sh
Run Package
Starting the Docker service (Internet connection required for first time)

bash
sudo airbot_server -i can1 -p 50000
Keyboard control

bash
python3 -m airbot_examples.task_kbd_ctrl -p 50000
Joystick control (Modify namespace)

bash
cd airbot-environment-deployment
python3 airbot_joy_D1.py --namespace d13042528 --port 50000
Joystick Mapping Reference
摇杆通道分布示意（参考下图）
<img src="1.png" alt="摇杆通道示意图" width="400">

Channel Definition
Channel	Physical Function
1	Right stick left/right
2	Right stick forward/back
3	Left stick forward/back
4	Left stick left/right
5	Left button
6	Left 3‑step switch
7	Right button
8	Right 3‑step switch
Button Functions
Button	Action
Left button (Ch5)	Press → Enter Cartesian velocity mode
Release → Enter Joint control mode
Left 3‑step switch (Ch6)	Combined with Channel 4:
- In Cartesian velocity mode → Select rotation around X / Y / Z axis
- In Joint control mode → Select joint group (1-2 / 3-4 / 5-6)
Right button (Ch7)	Short press → Toggle gripper
Long press → Move to home position (⚠️ keep safe distance)
Right 3‑step switch (Ch8)	3‑step speed control (top position = max speed, use with caution)
Stick Functions (by Mode)
🔹 Cartesian Velocity Mode
Stick Action	Control Effect
Right stick left/right (Ch1)	Linear motion along Y axis
Right stick forward/back (Ch2)	Linear motion along X axis
Left stick forward/back (Ch3)	Linear motion along Z axis
Left stick left/right (Ch4)	Combined with left 3‑step switch (Ch6) → rotation around X / Y / Z axis
🔹 Joint Control Mode
Stick Action	Control Effect
Right stick left/right (Ch1)	Coordinated with left 3‑step switch (Ch6) to control joint group motion
Right stick forward/back (Ch2)	Coordinated with left 3‑step switch (Ch6) to control joint group motion
Left stick forward/back (Ch3)	No control
Left stick left/right (Ch4)	No control
