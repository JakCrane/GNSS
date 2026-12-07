High Level Plan
    Super robust state estimator for drone or landing rocket (not flight computer)

    some kind of external connector, like rocketry but not 6 pin molex

    tighlty coupled 2 mcu set up

    L1 + L5

    GPS, Galileo, BeiDou

    max 32 channels

    RTK Dual-band, real time (data coming from either usbc or connector from lora module )

    1-2cm precision

    lidar pointing downwards for height detection at the hardest point

Current assumption is this is a positioning specific module, RTK carries most of it and will stream the info via ethernet

![alt text](first_draft_systems_diagram.png)