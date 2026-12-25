# Cube handover — ملاحظات للعمل على youBot2

## التشغيل (Ubuntu 22.04 + ROS 2 Humble + Webots)
    sudo apt install ros-humble-webots-ros2
    mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
    git clone -b sham-robot1 https://github.com/qamarsanteer/cube_handover.git

## الموجود
- matrix_reader: يقرأ المربعات الثمانية وينشر الخطة على /color_plan.
- youbot_driver: goto و turn و arm_pose و gripper للروبوتين.
- scripts/mission.py: مهمة youBot1 (المكعبات الأربعة). لم تُجرَّب كاملة بعد.

## المطلوب: youBot2
1. استنى "on_platform" على /handover (std_msgs/String).
2. خذ المكعب من (-0.95, 0.0) على المنصة.
3. حطه على (0.95, 0.0).
4. ارجع لـ (0.0, 0.0) ثم انشر "delivered" على /handover.

## أوامر youBot2
    /youBot2/goto      geometry_msgs/Point   (x, y)
    /youBot2/turn      std_msgs/Float64      (زاوية مطلقة بالدرجات)
    /youBot2/arm_pose  std_msgs/String       (reset, front_plate, front_floor)
    /youBot2/gripper   std_msgs/String       (open, close)
    /youBot2/goto_done std_msgs/String       (reached: بعد goto أو turn)

youBot2 فوق المنصة، فسطح المنصة بالنسبة إله هو الأرض: استعمل front_floor.
يقف على x=-0.55 ووجهه 180 للأخذ، وعلى x=0.55 ووجهه 0 للوضع (محسوب، غير مجرّب).

## لتجربة youBot1 بدون youBot2
انقل المكعب بالماوس إلى (0.95, 0.0, 0.125) ثم:
    ros2 topic pub --once /handover std_msgs/msg/String "{data: delivered}"

## البناء والتشغيل (3 نوافذ)
بكل نافذة أولاً:

    source /opt/ros/humble/setup.bash
    cd ~/ros2_ws

نافذة 1:

    colcon build --symlink-install
    source install/setup.bash
    ros2 launch cube_handover world_launch.py

نافذة 2 (بعد ما يفتح Webots):

    source install/setup.bash
    ros2 run cube_handover matrix_reader --ros-args -p timeout:=600.0

نافذة 3:

    source install/setup.bash
    python3 src/cube_handover/scripts/mission.py
