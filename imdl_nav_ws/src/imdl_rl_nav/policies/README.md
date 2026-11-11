Trained policies for the robot. `policy.npz` is the default used by
`navigation.launch.py controller:=rl`. Copy a new one here with

    cd training
    cp runs/<run>/policy.npz ../imdl_nav_ws/src/imdl_rl_nav/policies/policy.npz

then `nav_build` again. Write down in the commit message which run it came from.
