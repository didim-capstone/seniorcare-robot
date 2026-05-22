# Senior Care Robot

## Overview
This ROS2 package is developed for the Capstone project Senior Care Robot.  
It provides the basic structure for implementing the high-level control logic of a senior care robot.

---

## Operating Environment
- **ROS2 Humble**
- **Ubuntu 22.04**

---

## Requirements

```bash
sudo apt install ros-humble-py-trees
sudo apt install ros-humble-py-trees-ros
```
---
<br>

## Tailscale
- In Jetson )
```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up
tailscale ip -4
```
 : 이후 터미널에 뜬 링크에 들어가서 로그인(이후 노트북에서도 같은 계정으로 로그인)<br><br>


- In your Laptop ) 
```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up
```
<br>

- connect)
```bash
ssh -p YOUR_PORT jetson@TAILSCALE ip
```
