
​	D1 airbot-play Control Demo


## Environment Deployment

```bash
git clone http://git.ddt.dev:9281/wuyunzhou/airbot-environment-deployment.git
cd airbot-environment-deployment
bash install.sh
```

## Run Package

Starting the Docker service(Internet connection required for first time)
```bash
sudo airbot_server -i can1 -p 50000
```

Keyboard control
```bash
python3 -m airbot_examples.task_kbd_ctrl -p 50000
```
Joystick control(Modify namespace)
```bash
cd airbot-environment-deployment
python3 airbot_joy_D1.py --namespace d13042528 --port 50000
```