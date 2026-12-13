# Architecture

There are two systems. They share a cloud machine, but hardly any running code. Back to [HANDOVER.md](HANDOVER.md).

- **Simulated drone** (left): its parts talk over ROS 2, inside one Docker container.
- **Handheld map** (right): no ROS and no simulation. It uses the same container only for the GPU and cuVSLAM.

```mermaid
flowchart TB
    browser(["Browser on the laptop"])

    subgraph cloud["Brev instance, container isim-isaac-sim-1"]
        subgraph simside["Simulated drone"]
            sim["Isaac Sim 6.0<br/>scene, flight, autopilot, camera"]
            det["People detector<br/>people_detector_node.py"]
            slam["Visual SLAM<br/>vslam_node.py"]
            dash["Dashboard, port 8230<br/>dashboard_node.py"]
        end
        subgraph mapside["Handheld map"]
            node["Map node, port 8233<br/>kinect_map_node.py, cuVSLAM"]
            walks[("Recorded walks<br/>/isaac-sim/kinect_walks")]
        end
    end

    subgraph unit["Handheld unit"]
        kinect["Kinect v1"]
        nano["Jetson Nano, YOLOv8n<br/>nano_kinect_people.py"]
    end
    relay["SSH relay on the laptop<br/>nano_tunnel.sh"]

    sim -->|"colour, depth"| det
    sim -->|"colour, depth"| slam
    sim -->|"true positions"| dash
    det -->|"people, distances"| dash
    slam -->|"camera position"| sim
    slam -->|"camera position"| dash
    dash -->|"fly commands"| sim

    kinect -->|"USB"| nano
    nano -->|"images, people"| relay
    relay -->|"SSH, 8232"| node
    node -->|"every frame"| walks

    browser -->|"web viewer, 8210"| sim
    browser -->|"SSH tunnel"| dash
    browser -->|"SSH tunnel"| node
```

Not drawn: the web viewer is a second container, `isim-web-viewer-1`. The Nano can also replace the simulation's detector, over port 8231 and the same relay. On the v2 branches, `kinect_map_tracks.py` can run instead of the map node and adds person numbers.

**How a person gets on the map.** The Nano finds a person and measures the distance in the depth image. The cloud works out where the camera is. Camera position plus "where the Nano saw them" gives a dot. The simulated drone does the same, and can also compare the result with the truth.
