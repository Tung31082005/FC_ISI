# aerial-autonomy-stack—a Faster-than-real-time, Autopilot-agnostic, ROS2 Framework to Simulate and Deploy Perception-based Drones (arXiv:2602.07264v1)

> **Nguồn gốc / URL:** https://arxiv.org/html/2602.07264v1

---

## aerial-autonomy-stack—a Faster-than-real-time, Autopilot-agnostic,ROS2 Framework to Simulate and Deploy Perception-based Drones

Unmanned aerial vehicles are rapidly transforming multiple applications, from agricultural and infrastructure monitoring to logistics and defense.
Introducing greater autonomy to these systems can simultaneously make them more effective as well as reliable.
Thus, the ability to rapidly engineer and deploy autonomous aerial systems has become of strategic importance.
In the 2010s, a combination of high-performance compute, data, and open-source software led to the current deep learning and AI boom, unlocking decades of prior theoretical work.
Robotics is on the cusp of a similar transformation.
However, physical AI faces unique hurdles, often combined under the umbrella term “simulation-to-reality gap”.
These span from modeling shortcomings to the complexity of vertically integrating the highly heterogeneous hardware and software systems typically found in field robots.
To address the latter, we introduceaerial-autonomy-stack, an open-source, end-to-end framework designed to streamline the pipeline from (GPU-accelerated) perception to (flight controller-based) action.
Our stack allows the development of aerial autonomy using ROS2 and provides a common interface for two of the most popular autopilots: PX4 and ArduPilot.
We show that it supports over 20×\timesfaster-than-real-time, end-to-end simulation of a complete development and deployment stack—including edge compute and networking—significantly compressing the build-test-release cycle of perception-based autonomy.

Open-source repository:aerial-autonomy-stack

### IIntroduction

The research domain of aerial robotics, encompassing compact consumer drones as well as sophisticated uncrewed aerial systems (UAS), is witnessing explosive growth.
Over the last decade, platforms have evolved from simple aerial photography tools into high-performance machines capable of high-speed racing and precision agriculture.
Modern applications range from search-and-rescue missions to automated power line inspections.

All of the latest developments have been driven by a combination of priorities, pioneered by industry, academia, or defense.
Commercial companies are deploying autonomous delivery networks, aerial survey fleets, and drone shows with thousands of robots.
The academic community has pushed the envelope of high-speed drone racing beyond human performance[1,2].
Recent geopolitical events highlighted the versatility of drones in security beyond traditional intelligence, surveillance, and reconnaissance roles.
Autonomy can now serve as a crucial force multiplier, enabling effective operation within electronically degraded environments and contested airspace.
Hence, the ability to engineer and deploy robust aerial autonomy represents a vital strategic capability[3,4,5].

Despite this demand, the development landscape for aerial robotics remains significantly fragmented[6].
Simulation tools vary widely and tend to be tailored to specific applications and niches[7].
A strong ecosystem of open-source autopilots exists, yet the associated development tools typically focus on real-time, single-vehicle simulation, using standard sensors like barometers and IMUs, for low-level debugging.
In contrast, advanced perception tools—such as YOLO for object detection and SLAM algorithms—are often developed independently from the control stack.
This disconnect results in a scarcity of fully integrated solutions—at odds with the aerospace industry’s long-standing reliance on vertical integration for reliability.

Withaerial-autonomy-stack(Figure1), we aim to close this gap by introducing a unified, open-source[16]research framework for the development and deployment of aerial robots.
The contributions of this work include:

- •a unified development environment—we provide a development playground that supports perception-enabled (with RGB cameras and 3D LiDARs) autonomy for both the PX4 and ArduPilot ecosystems, streamlining cross-platform research;
- •a standardized autopilot interface—our stack introduces an autopilot-agnostic ROS2 action-based interface for PX4 and ArduPilot, to implement autonomy using modern software design principles;
- •high-performance simulation—we demonstrate faster-than-real-time, multi-vehicle, software-in-the-loop capabilities, performing end-to-end simulation that includes RGB camera feeds, LiDAR odometry, and onboard GPU-accelerated YOLO inference;
- •a containerized architecture—we leverage Docker containers to achieve three critical goals:–accurately emulate the complex networking topologies of multi-agent systems;–enable multi-target compilation, allowing the same source code to be used for both simulation and physical deployment;–facilitate distributed hardware-in-the-loop simulation, incorporating NVIDIA Jetson modules and RF communication links, to validate onboard compute and wireless configurations.

a unified development environment—we provide a development playground that supports perception-enabled (with RGB cameras and 3D LiDARs) autonomy for both the PX4 and ArduPilot ecosystems, streamlining cross-platform research;

a standardized autopilot interface—our stack introduces an autopilot-agnostic ROS2 action-based interface for PX4 and ArduPilot, to implement autonomy using modern software design principles;

high-performance simulation—we demonstrate faster-than-real-time, multi-vehicle, software-in-the-loop capabilities, performing end-to-end simulation that includes RGB camera feeds, LiDAR odometry, and onboard GPU-accelerated YOLO inference;

a containerized architecture—we leverage Docker containers to achieve three critical goals:

- –accurately emulate the complex networking topologies of multi-agent systems;
- –enable multi-target compilation, allowing the same source code to be used for both simulation and physical deployment;
- –facilitate distributed hardware-in-the-loop simulation, incorporating NVIDIA Jetson modules and RF communication links, to validate onboard compute and wireless configurations.

accurately emulate the complex networking topologies of multi-agent systems;

enable multi-target compilation, allowing the same source code to be used for both simulation and physical deployment;

facilitate distributed hardware-in-the-loop simulation, incorporating NVIDIA Jetson modules and RF communication links, to validate onboard compute and wireless configurations.

### IIRelated Work

The existing landscape111https://github.com/ROS-Aerial/of open-source autopilots provides a robust foundation for flight control, but typically does not include out-of-the-box high-level autonomous capabilities.
PX4 is a standard choice for academic research, commonly paired with Gazebo for software-in-the-loop (SITL) simulation, although it currently lacks native provisions for hardware-in-the-loop (HITL) validation and advanced perception.
ArduPilot commands significant popularity among hobbyists and commercial integrators, offering similar SITL features but facing comparable limitations regarding integrated perception-based autonomy.

Meanwhile, Betaflight prevails in the drone racing niche but offers limited SITL support and minimal autonomy features.
In most existing frameworks, perception modules are stacked in ad hoc fashion alongside the simulator, adding friction to deployment and reproducibility.

Aerial simulators are equally important, yet fragmented; for a comprehensive review, we refer to[7].
Researchers prioritizing reinforcement learning often utilize simple[17]or high-performance[18]engines, which can offer massive data throughput and parallelization but lack the autopilot SITL integrations that are crucial for deployment.
Similarly, high-fidelity rendering engines such as Flightmare[19], AirSim[20]provide the visual richness required for vision-based navigation but impose high computational overhead and are not natively integrated with the multi-target architecture software required by edge devices.
Other simulators address specific niches, e.g. RotorPy[21]for aerodynamic fidelity.
However, few solutions merge these capabilities into a single workflow, from simulation to the physical edge.

Among the software stacks attempting to unify these components (see TableI), Aerostack2[22,9]offers a ROS2 framework for multi-robot autonomy compatible with several autopilots. It relies on a plugin architecture that can add flexibility but also introduce integration overhead.
The MRS System[14], originally built on a legacy ROS architecture, has several demonstrated successes in the field deployment of multi-robot systems based on PX4.

Projects such as XTDrone[15]address multi-vehicle simulation across diverse platforms but function primarily as a simulation tool rather than a deployable, containerized stack.
UAL[12]provides a hardware abstraction layer for multiple autopilots but it is still based on a ROS1 framework[23].

Newer frameworks such as Agilicious[10]and Crazyswarm2[11,24]are highly specialized for agile maneuvers and indoor nano-drone swarms, respectively, and are less applicable to general-purpose and outdoor autonomy.
Aerialist[8]focuses on automated test generation and log analysis rather than providing a deployment-time solution.

Our stack uniquely builds upon these precedents, offering a vertically integrated alternative that simultaneously addresses the multi-agent and multi-autopilot flexibility of[9]and the perception-heavy focus of[13], all while supporting ROS2 and vertical take-off and landing (VTOL) platforms.

### IIIRationale

The “sim2real gap”[25,26]is an umbrella term used to capture the many discrepancies—including in sensing and dynamic models—between simulations and the field deployment of robots.
It is often blamed for stifling progress in physical AI and robotics.
In the context of aerial robotics, sim2real research has typically focused on mitigating the errors arising from aerodynamic phenomena—such as drag, ground effect, and rotor downwash—that require non-linear and computationally expensive modeling[27].
However, we posit that the sim2real gap also has a system engineering aspect that is frequently underestimated.
It is not merely a failure of physics modeling, but also a failure of integration, as significant performance degradation and information loss occur at the interfaces between disparate software and hardware components.

Theaerial-autonomy-stackhelps mitigate the system engineering aspects of the sim2real gap.
Its software architecture follows two cardinal principles:(i)simplicity and(ii)end-to-endness.
The first is paramount to maximize reliability and minimize failure modes—as code complexity correlates with bug density and maintenance costs[28]—which is crucial for aerospace and defense applications.
The second principle allows for cross-layer optimization along a single, vertically integrated stack—which leads to more effective compute power usage, lower friction in field deployments, and a reduced logistical footprint.
End-to-endness also enables to run integration tests directly within CI/CD pipelines, greatly expediting the development cycle.

### IVAerial Autonomy Stack

This project aims to accelerate the iterative cycle of ideation, development, simulation, testing, and deployment of autonomous drones.
We do so by unifying these stages into a single cohesive workflow (Figure2and Figure5) that can drastically reduce the time-to-market and experimental risk associated with creating novel aerial robotics.

#### IV-AThird-party Integrations

Integrating the necessary open-source tools requires rigorous version alignment and dependency management.
We consolidate all resources into a single stack to resolve the technical friction often encountered in end-to-end systems (e.g., when combining flight control firmware with AI frameworks).

##### IV-A1Simulator

We select Gazebo Sim (Harmonic)222https://github.com/gazebosimas the core engine due to its modern architecture and modular design.
It provides essential features such as clock synchronization with ROS2 and configurable sensor plugins for cameras and GPU-accelerated LiDARs.
Crucially, the engine supports headless operation for CI/CD pipelines, pausing, and faster-than-real-time (FTRT) stepping.
For its physics engine, it uses ODE, while rendering leverages Ogre2 and OpenGL, optimized for NVIDIA hardware acceleration.

##### IV-A2Autopilot Firmware

We support the two dominant open-source flight stacks to ensure broad applicability across research and industry.

PX4333https://github.com/PX4/PX4-Autopilotis favored for its modular architecture and widespread adoption in academic research.
We utilize the native gz-bridge interface to let the PX4 SITL target interact with Gazebo Sim.
Our stack currently supports PX4’s standard quadcopter and VTOL configurations, yet the firmware is also compatible with fixed-wing planes and, experimentally, with rovers, airships, helicopters, and more.

ArduPilot444https://github.com/ArduPilot/ardupilotis integrated for its proven reliability, success in commercial applications, and adoption by the hobbyist community.
We utilize the ardupilot-gazebo555https://github.com/ArduPilot/ardupilot_gazeboplugin to bridge the firmware SITL target with Gazebo Sim.
As for PX4, we support quadcopter and quadplane (VTOL) configurations but the ArduPilot ecosystem includes several more vehicle types, including blimps, rovers, and submarines.

##### IV-A3Middleware

A robust middleware layer is essential to enable inter-device and inter-process communication. The landscape of robotics middleware is often fragmented; we select a compact but comprehensive suite of standard tools to ensure interoperability.

ROS2666https://github.com/ros2Humble serves as the primary application layer, handling nodes and message orchestration. It acts as the backbone for high-level decision-making, connecting the autopilot interfaces with the perception and mission planning modules.

Micro-XRCE-DDS777https://github.com/eProsima/Micro-XRCE-DDSis used to handle low-level, high-frequency communication, optimizing throughput for constrained networks.
In our stack, it serves as the primary bridge between the PX4 uORB internal messaging and the ROS2 application layer.

MAVROS888https://github.com/mavlink/mavrosalso acts as an autopilot-to-application bridge, translating MAVLink streams into ROS2 topics and services for a companion computer.
While ArduPilot offers experimental DDS support, our stack also includes MAVROS to leverage its stabler legacy interface.

GStreamer999https://github.com/GStreamer/gstreameris used for low-latency video streaming from both simulated and real-life cameras to the computer vision node.
We implement a custom Gazebo-GStreamer bridge to capture the virtual camera buffer and encode it with hardware acceleration.
This mimics the input for the decoding pipeline used for physical CSI cameras (e.g., IMX219), allowing the exact same perception code to run in both simulation and deployment, without modification.

We integrate Zenoh101010https://github.com/eclipse-zenohto enable efficient peer-to-peer bridging of isolated ROS2 domains. This allows each edge device (drone) to maintain its own local namespace while selectively replicating data across unreliable wireless links often found in field operations.

##### IV-A4Ground Segment

For mission planning and monitoring, we include both graphical and command line tools.

We utilize QGC111111https://github.com/mavlink/qgroundcontrolfor mission planning, parameter customization, and real-time flight monitoring in simulation, just as we would for real-world flights.

We utilize a custom MAVLink acquisition and routing node---bridged with Zenoh---to encapsulate select telemetry data, ensuring they are shared between the ground station and all vehicles controlled by our stack.
We leverage its C-library implementation121212https://github.com/mavlink/c_library_v2.

##### IV-A5Perception

Autonomy requires robust interpretation of environmental data from high-bandwidth sensors.

We integrate Ultralytics YOLOv8131313https://github.com/ultralytics/ultralytics[29]for real-time object detection. We default to the nano version of the model to prioritize inference speed.
We use it to process RGB camera streams to label objects and publish bounding boxes (using ROS2) for visual servoing.

The YOLO models are exported to the Open Neural Network Exchange141414https://github.com/microsoft/onnxruntimeformat to ensure portability across different GPU-accelerated inference backends (i.e., TensorRT on Jetson/deployment and CUDA on desktop/simulation).

For LiDAR-based odometry, we integrate KISS-ICP151515https://github.com/PRBonn/kiss-icp[30]due to its speed and minimal dependencies.
It provides a robust ego-motion baseline estimation without the computational overhead of full optimization-based SLAM frameworks.

##### IV-A6Analysis

Finally, we include a set of tools for post-mission analysis, debugging, and performance validation.

A web-based tool for visualizing uLog data, essential for probing into PX4 estimator states and, for real flights, vibration analysis161616https://github.com/PX4/flight_review.

Provides powerful command-line log analysis for ArduPilot binary logs, supporting custom graphing and data introspection171717https://github.com/ArduPilot/MAVProxy.

A fast, intuitive tool for visualizing ROS2 bag files and time-series data, including PX4 logs181818https://github.com/facontidavide/PlotJuggler.

#### IV-BModels

Theaerial-autonomy-stackincludes a library of vehicles (Figure3) and simulation worlds (Figure4), covering a wide spectrum of aerial applications.

##### IV-B1Aerial Vehicles

We support four SDF models provided by the PX4 and ArduPilot SITL suites for Gazebo Sim.

- •Quadcopters: for PX4, theHolybro X500v2, a simple carbon-fiber development platform with a 500mm frame and 10-inch propellers; for ArduPilot, the3DR Iris, a legacy model with a 550mm frame, often used in academic research.
- •QuadPlane VTOLs: for PX4, theStandard VTOLmodel, based on a∼\sim2m wingspan airframe, with completely separate controls for multicopter (four electric lift motors) and fixed-wing flight (a rear pusher prop and elevons); for ArduPilot, theALTI Transition QuadPlane, a 3-meter wingspan commercial endurance VTOL also combining four vertical and one pusher motor.

Quadcopters: for PX4, theHolybro X500v2, a simple carbon-fiber development platform with a 500mm frame and 10-inch propellers; for ArduPilot, the3DR Iris, a legacy model with a 550mm frame, often used in academic research.

QuadPlane VTOLs: for PX4, theStandard VTOLmodel, based on a∼\sim2m wingspan airframe, with completely separate controls for multicopter (four electric lift motors) and fixed-wing flight (a rear pusher prop and elevons); for ArduPilot, theALTI Transition QuadPlane, a 3-meter wingspan commercial endurance VTOL also combining four vertical and one pusher motor.

##### IV-B2On-board Sensors

We customize all four of these vehicle SDF models with a common suite of sensors to support advanced autonomy applications:

- •RGB camera: a fixed front-facing EO sensor. It is configured to output a 320-by-240 pixel stream at 8Hz with a 100° field-of-view (FOV), supporting visual servoing and YOLO-based object detection.
- •360° LiDAR: a 3D laser scanner modeled after the Livox Mid-360. It provides 360° horizontal and 60° vertical FOV (with 240 and 40 channels at 4Hz, respectively), generating point clouds for KISS-ICP odometry, obstacle avoidance, and SLAM.

RGB camera: a fixed front-facing EO sensor. It is configured to output a 320-by-240 pixel stream at 8Hz with a 100° field-of-view (FOV), supporting visual servoing and YOLO-based object detection.

360° LiDAR: a 3D laser scanner modeled after the Livox Mid-360. It provides 360° horizontal and 60° vertical FOV (with 240 and 40 channels at 4Hz, respectively), generating point clouds for KISS-ICP odometry, obstacle avoidance, and SLAM.

These default sensor parameters are chosen to balance performance with realism. Nevertheless, they can be easily customized to simulate different or higher resolution sensors.

##### IV-B3Worlds

We include a diverse set of 3D environments, each designed to validate perception-based autonomy in different scenarios.

- •Empty: a simple world with minimal computational overhead, ideal for unit testing and CI/CD pipelines.
- •Plain: a flat environment featuring a high-resolution GIS ground texture for optical flow validation, populated with simple static obstacles (e.g., parked cars) to test basic object detection.
- •Mountain: a 3D environment based on photogrammetry with a complex terrain topology, designed to develop and test terrain-following algorithms.
- •City: a dense urban environment with high-rise structures, to test obstacle avoidance planners and occlusion handling in visual tracking.

Empty: a simple world with minimal computational overhead, ideal for unit testing and CI/CD pipelines.

Plain: a flat environment featuring a high-resolution GIS ground texture for optical flow validation, populated with simple static obstacles (e.g., parked cars) to test basic object detection.

Mountain: a 3D environment based on photogrammetry with a complex terrain topology, designed to develop and test terrain-following algorithms.

City: a dense urban environment with high-rise structures, to test obstacle avoidance planners and occlusion handling in visual tracking.

#### IV-CDockerization

Theaerial-autonomy-stackis distributed as a Dockerized application to maximize its portability.
We tested it on Ubuntu 22.04 LTS, 24.04 LTS, and Windows 11 Pro/Enterprise via WSL2.
Two critical requirements are(i)the NVIDIA graphics driver and(ii)the NVIDIA Container Toolkit, which enable containerized processes to access the host GPU for OpenGL rendering and CUDA inference.

The stack is architected around three container images:

- •thesimulation-imagecontains Gazebo Sim, the compiled PX4/ArduPilot SITL binaries, and the complete library of aircraft and world SDF assets; it serves as the digital twin of the physical environment;
- •theground-imagehosts QGroundControl, for operator oversight, alongside the MAVLink and Zenoh bridges;
- •theaircraft-imagecontains the ROS2 autonomy stack, the autopilot interface middleware (uXRCE-DDS or MAVROS), and the perception pipelines; crucially, it is created from the same Dockerfile for both simulation and deployment, minimizing the sim2real gap.

thesimulation-imagecontains Gazebo Sim, the compiled PX4/ArduPilot SITL binaries, and the complete library of aircraft and world SDF assets; it serves as the digital twin of the physical environment;

theground-imagehosts QGroundControl, for operator oversight, alongside the MAVLink and Zenoh bridges;

theaircraft-imagecontains the ROS2 autonomy stack, the autopilot interface middleware (uXRCE-DDS or MAVROS), and the perception pipelines; crucially, it is created from the same Dockerfile for both simulation and deployment, minimizing the sim2real gap.

##### IV-C1Multi-target Compilation

Supporting both simulation and flight hardware requires multi-architecture builds to enable a “write once, deploy everywhere” philosophy.

- •amd64images: we start from a base image supporting thex86_64architecture for all three images (simulation, ground, aircraft) to enable high-performance simulation on developer workstations and CI servers.
- •arm64/Jetson images: we also include anaarch64base image specifically for theaircraft-image. This supports compilation and deployment on NVIDIA Jetson191919https://developer.nvidia.com/embedded/jetpackcomputers (JetPack 6/L4T 36) without any code change.

amd64images: we start from a base image supporting thex86_64architecture for all three images (simulation, ground, aircraft) to enable high-performance simulation on developer workstations and CI servers.

arm64/Jetson images: we also include anaarch64base image specifically for theaircraft-image. This supports compilation and deployment on NVIDIA Jetson191919https://developer.nvidia.com/embedded/jetpackcomputers (JetPack 6/L4T 36) without any code change.

We also adopt a dual-architecture strategy for inference. On theamd64images for simulation, we utilize the ONNX CUDA runtime, whilearm64images for deployment on Jetson leverage the ONNX TensorRT runtime. For the latter, we quantize the model weights to FP16, achieving up to 50Hz inference on Orin NX for the nano model with input size of 640.

##### IV-C2Networking

A major differentiating aspect of theaerial-autonomy-stackis its ability to capture the networking architecture of a multi-robot system from the early stages of development. Using Docker, we isolate containers on two virtual networks, forcing their components to communicate via standard IP protocols.

The “internal”SIM_SUBNETmimics the physical cabling inside a drone’s frame.

- •The UDP connection between autopilot SITL and DDS/MAVROS simulates the high-speed Ethernet link between a Pixhawk 6X flight controller and the Jetson.
- •The UDP GStreamer stream simulates the CSI camera interface, piping raw video frames from the Gazebo sensor to the perception node.
- •The ROS2 LiDAR bridge simulates the Ethernet connection of a physical LiDAR.
- •The UDP MAVLink connection provides telemetry streams (split by mavproxy) to QGroundControl and theground-imagecontainer.

The UDP connection between autopilot SITL and DDS/MAVROS simulates the high-speed Ethernet link between a Pixhawk 6X flight controller and the Jetson.

The UDP GStreamer stream simulates the CSI camera interface, piping raw video frames from the Gazebo sensor to the perception node.

The ROS2 LiDAR bridge simulates the Ethernet connection of a physical LiDAR.

The UDP MAVLink connection provides telemetry streams (split by mavproxy) to QGroundControl and theground-imagecontainer.

The “external”AIR_SUBNETmimics the IP radio link between multiple drones and a ground station computer.

- •This is the network hosting the Zenoh-ROS2 bridge for inter-robot state-sharing, optimized to handle discovery and serialization over lossy Wi-Fi or mesh links.

This is the network hosting the Zenoh-ROS2 bridge for inter-robot state-sharing, optimized to handle discovery and serialization over lossy Wi-Fi or mesh links.

### VSoftware-in-the-loop Capabilities

This work expands upon traditional SITL workflows by shifting the focus from a component-based approach to a system-holistic one.
By encapsulating the entire development environment,aerial-autonomy-stackallows researchers to validate complex behaviors—involving perception and control—safely and efficiently before committing to expensive flight hours.

#### V-ANetworked Multi-robot Simulation

Developing and testing multi-agent systems typically requires a fleet of physical machines or a complex cluster.
Our stack allows to simulatenetworkedswarms of quadcopters and VTOLs on a single developer’s laptop.
This consolidation is typically challenging because of namespace collisions and resource contention.

Implementation:We leverage Docker’s network isolation to assign each simulated vehicle its own virtual IP address and uniqueROS_DOMAIN_ID.
This architecture ensures that agents communicate only through defined channels, accurately mirroring the constraints of a physical ad-hoc network while executing on a single host.

#### V-BFaster-than-real-time Simulation

We provide native support for FTRT simulation, incorporating full perception pipelines and pause/resume functionality, essential for reinforcement learning applications.

Accelerating simulation is not merely a matter of increasing frame rates; it requires strict temporal synchronization across the entire stack.
If the simulation runs faster than the wall-clock, the autopilot and perception nodes must be decoupled from the system time and driven exclusively by the synthetic clock.
Failure to enforce this lockstep would result in watchdog timeouts, where estimators reject sensor data, leading to catastrophic instability.

Implementation:To address this, we configure theros_gz_bridgeto broadcast the simulation time to the/clocktopic. All ROS2 nodes are configured to subscribe to this source.
When scaling to multiple agents, this requires careful orchestration across ROS domains to ensure all agents synchronize to the master simulation clock.

Achieving FTRT with high-fidelity perception is computationally demanding.
CPU-based rendering constitutes a significant bottleneck.
For rendering, we utilize the NVIDIA Container Toolkit to let host GPU passthrough into the Docker containers, allowing Gazebo’s Ogre2 engine to render camera and LiDAR frames at rates far exceeding real-time requirements.
Similarly, CUDA-accelerated YOLO models leverage the mapped GPU to perform inference on every simulated frame without stalling the physics loop.

#### V-CEnd-to-end, Vertically Integrated CI/CD

Finally, theaerial-autonomy-stackallows the validation of an end-to-end system—from perception to actuation—within a unified CI/CD pipeline.

Implementation:Traditional development often relies on unit tests that mock external dependencies, failing to capture integration errors (such as version mismatches).
We mitigate this by using a single Dockerfile to create the sameaircraft-imagefor bothamd64simulation andarm64deployment.
Vertical integration ensures that a successful pass of the CI/CD pipeline guarantees the compatibility of the entire software stack, including middleware and libraries, significantly reducing the “it works on my machine” syndrome during field trials.

### VIHardware-in-the-loop Capabilities

Hardware-in-the-loop simulation is an essential validation step for safety-critical aerospace systems, narrowing the gap between pure simulation and flight tests.
Traditionally, HITL has focused on the validation of the microcontroller-based flight controller unit (FCU).
However, with modern SITL simulation—where the exact firmware binary executes against the simulator with synchronized clocks—the role of FCU-level HITL is partially diminished.

In perception-based autonomy, a potentially more critical “architectural sim2real gap” lies not in the flight controller, but in the companion computer.
The disparity in architecture—typicallyx86_64for development andarm64for deployment—combined with vast differences in GPUs, thermal budgets, and memory bandwidth, often results in severe performance degradation when moving from a developer’s workstation to the deployment edge device.
Furthermore, accurate validation of multi-robot behaviors requires testing the actual physical communication layer, which simulations cannot perfectly model.

To address these blind spots, our stack supports two distinct levels of HITL validation (Figure5).

#### VI-AJetson-in-the-loop Validation

The primary goal is to validate the computational viability of the perception and control stack on the target hardware. This validation ensures that deep learning models fit within the constrained GPU memory of the edge device and that inference latency remains acceptable under thermal load, preventing unexpected frequency throttling during flight.

Implementation:We leverage the Dockerized architecture to decouple the simulation and the autonomy components of the stack.
Thesimulation-imagecontainer runs on a high-performance desktop workstation, handling physics and rendering.
Theaircraft-imagecontainer is deployed directly onto the physical NVIDIA Jetson Orin modules.
These are connected via two Gigabit Ethernet interfaces (one forSIM_SUBNETand one forAIR_SUBNET)
The workstation streams simulated camera feeds and autopilot telemetry to the Jetson, mimicking physical sensors, while the Jetsons perform TensorRT inference, compute control actions, and send them back to the simulator via the autopilot interface.

#### VI-BComms-in-the-loop Validation

This mode aims to stress-test the multi-agent coordination logic against the realities of RF communication—such as bandwidth saturation, packet loss, and latency jitter—which are difficult to model synthetically.

Implementation:Expanding on the Jetson-in-the-loop setup, we replace the Ethernet link for theAIR_SUBNETwith the actual wireless hardware (e.g., Mesh radios) intended for the mission.
The simulation computer and the Jetsons remain connected through theSIM_SUBNETfor the synthetic high-bandwidth sensor data, while the inter-vehicle information sharing on theAIR_SUBNETmoves exclusively over the air.
This exposes the system to real-world interference and connection drops, allowing developers to tune Quality of Service (QoS) policies and robustness logic even before the field trials.

### VIIAutopilot-agnostic ROS2 Actions

Advanced autonomy requires communication paradigms that support long-running behaviors with continuous feedback—a capability often lacking in basic publisher/subscriber or service/request models. ROS2 Actions address this gap by allowing a client to initiate a goal (e.g., Takeoff) and receive periodic updates on progress (e.g., the current altitude) until the final success or failure state.

PX4’s internal uORB messaging system is inherently publisher/subscriber, and its DDS bridge exposes these topics directly to ROS2, requiring a developer to manage state machines manually. Conversely, MAVROS (which our stack uses for ArduPilot) was originally developed on ROS1 and relies heavily on blocking service/request calls, which can stall the execution pipeline.

Inaerial-autonomy-stack, we introduce a modern abstraction layer that sits atop these autopilot-specific implementations. Theautopilot_interfacepackage provides a unified set of ROS2 Actions, allowing developers to write control logic that is agnostic to the underlying (PX4 or ArduPilot) firmware. Its interface exposes the following high-level behaviors (Figure6):

- •Takeoffinitiates the arming sequence and commands an ascent to a target altitude. For VTOLs, it includes a transition heading and a parking loiter.
- •Orbitcommands the vehicle to loiter around a specific location at a defined distance and altitude. For multicopters, it includes yaw control towards the center.
- •Landexecutes a landing at home sequence, managing the descent and, for VTOLs, the transition heading.
- •Offboardis a flexible action for low-level control, allowing the companion computer to bypass the autopilot’s internal navigator and drive the control loops directly. It supports multiple setpoint modes:–Trajectory (PX4): specific coordinates and velocities for precise waypoint navigation.–Velocity (ArduPilot): 3D velocity setpoints, ideal for visual servoing and target following.–Acceleration (ArduPilot): 3D acceleration setpoints, useful for trajectory smoothing.–Attitude (PX4): vehicle orientation and collective thrust for low-level control.–Rates (PX4): direct body-rate control for the most aggressive maneuvers.

Takeoffinitiates the arming sequence and commands an ascent to a target altitude. For VTOLs, it includes a transition heading and a parking loiter.

Orbitcommands the vehicle to loiter around a specific location at a defined distance and altitude. For multicopters, it includes yaw control towards the center.

Landexecutes a landing at home sequence, managing the descent and, for VTOLs, the transition heading.

Offboardis a flexible action for low-level control, allowing the companion computer to bypass the autopilot’s internal navigator and drive the control loops directly. It supports multiple setpoint modes:

- –Trajectory (PX4): specific coordinates and velocities for precise waypoint navigation.
- –Velocity (ArduPilot): 3D velocity setpoints, ideal for visual servoing and target following.
- –Acceleration (ArduPilot): 3D acceleration setpoints, useful for trajectory smoothing.
- –Attitude (PX4): vehicle orientation and collective thrust for low-level control.
- –Rates (PX4): direct body-rate control for the most aggressive maneuvers.

Trajectory (PX4): specific coordinates and velocities for precise waypoint navigation.

Velocity (ArduPilot): 3D velocity setpoints, ideal for visual servoing and target following.

Acceleration (ArduPilot): 3D acceleration setpoints, useful for trajectory smoothing.

Attitude (PX4): vehicle orientation and collective thrust for low-level control.

Rates (PX4): direct body-rate control for the most aggressive maneuvers.

Finally, for multicopter configurations, we also expose aRepositionservice. This allows for simple go-to commands that delegate path planning to the autopilot’s internal navigator.
This serves as a lightweight alternative toOffboardcontrol for simple point-to-point navigation where the explicit enforcement of lower-level constraints is not required.

### VIIIPerformance Results

TableIIsummarizes the faster-than-real-time throughput achieved by theaerial-autonomy-stackon a mobile workstation with an 13th Gen Intel Core i9 CPU, 64GB of RAM, and a 12GB NVIDIA RTX3500 Ada Generation GPU.

Column “Sim. Instances” denotes whether the workload was executed on a single instance of the stack or distributed across two parallel instances (splitting the drone fleet evenly).

The ODE physics timestep for the Gazebo environment is maintained at the default 4ms (250Hz) for PX4-based simulations, while for ArduPilot, we increase the default 1ms to 2ms (500Hz) to balance fidelity with performance.
On our testing hardware, the physics engine can sustain a raw Real-Time Factor (RTF) of approximately 15–20×\times, however, we cap it to 15×\timesto avoid jitter and ensure autopilot SITL stability.
Thus, the theoretical upper bound for faster-than-real-time sample generations is≤\leq15×\timesfor the single-instance experiments and≤\leq30×\timesfor the dual-instance configuration.

Each cell in TableIIis the average of 10 runs, each 250 simulated seconds long.
We evaluate the faster-than-real-time speed-ups when simulating 1, 2, 4, and 6 quadcopters simultaneously.
For each drone, we vary the computational load by including either both, each one, or neither of two simulated sensors:(i)a 320-by-240 pixels, 8 FPS, RGB camera, processed by Ultralytics YOLOv8n[29]at native resolution; and(ii)a 4Hz LiDAR with 360° (240 samples) horizontal FOV and 60° (40 samples) vertical FOV processed by KISS-ICP[30]odometry.

Our results show thataerial-autonomy-stackconsistently achieves above real-time performance across all tested scenarios.
Furthermore, in optimized configurations, it attains an effective aggregate speed-up in the order of∼\sim20×\times.
Crucially, we observe that the system is primarily compute-bound by CPU performance—saturated by physics updates and inter-process communication—rather than GPU inference capability, highlighting the efficiency of our hardware-accelerated perception stack.

### IXConclusions

We introducedaerial-autonomy-stack, an open-source, vertically integrated framework to help overcome the fragmentation of modern aerial robotics tooling.
Through meticulous hardware-software co-design, we fulfill the need for a unified perception-to-control workflow, enabling seamless transitions from simulation to deployment.
We successfully demonstrated that our stack supports faster-than-real-time simulation on consumer GPUs.
Furthermore, using containerization, we enabled networked multi-agent simulation and frictionless deployment to Jetson edge devices.

Current limitations include vehicle support restricted to multirotor and quad-plane VTOL configurations, and the lack of offboard multi-sensor fusion.
Although reinforcement learning APIs are part of theaerial-autonomy-stackpackage, they were excluded from this article to maintain a sharper focus on the system architecture and development/deployment cycle.
Future work will focus on SLAM integration, end-to-end learning, and outdoor field validation.

### XAcknowledgments

This work is supported by National Research Council Canada (NRC) and Defence Research and Development Canada (DRDC), partially, by its Canadian Saftey and Security program (DRDC CSS). The Canadian Safety and Security Program is a federally-funded program to strengthen Canada’s ability to anticipate, prevent/mitigate, prepare for, respond to, and recover from natural disasters, serious accidents, crime and terrorism through the convergence of science and technology with policy, operations and intelligence.

### References

- [1]E. Kaufmann, L. Bauersfeld, A. Loquercio, M. Müller, V. Koltun, and
D. Scaramuzza, “Champion-level drone racing using deep reinforcement
learning,”Nature, vol. 620, no. 7976, pp. 982–987, 2023.
- [2]M. Bosello, F. Pinzarrone, S. Kiade, D. Aguiari, Y. Keuter, A. AlShehhi,
G. Caminati, K. L. Wong, K. S. Chou, J. Halepota, F. Alneyadi, J. Panerati,
and G. Pau, “On your own: Pro-level autonomous drone racing in
uninstrumented arenas,”IEEE Robotics and Automation Letters,
vol. 11, no. 3, pp. 2674–2681, 2026.
- [3]S. Sai, A. Garg, K. Jhawar, V. Chamola, and B. Sikdar, “A comprehensive survey
on artificial intelligence for unmanned aerial vehicles,”IEEE Open
Journal of Vehicular Technology, vol. 4, pp. 713–738, 2023.
- [4]D. Floreano and R. J. Wood, “Science, technology and the future of small
autonomous drones,”Nature, vol. 521, no. 7553, pp. 460–466, 2015.
- [5]C. Zhong, Y. Zheng, W. Lijun, and W. Shen, “Cloud container technologies in
military applications,” in2025 21st Int. Conf. on Natural
Computation, Fuzzy Systems and Knowledge Discovery (ICNC-FSKD), 2025, pp.
727–736.
- [6]K. McGuire and R. Roche, “Up, Up, and Away: Adventures in Aerial Robotics,”
Keynote speech at the Open Source Summit Europe, November 2025, available at:https://youtu.be/HTsXCDTch2I.
- [7]C. A. Dimmig, G. Silano, K. McGuire, C. Gabellieri, W. Hönig, J. Moore, and
M. Kobilarov, “Survey of simulators for aerial robots: An overview and
in-depth systematic comparisons [survey],”IEEE Robotics & Automation
Magazine, vol. 32, no. 2, pp. 153–166, 2025.
- [8]S. Khatiri, S. Panichella, and P. Tonella, “Simulation-based testing of
unmanned aerial vehicles with aerialist,” in2024 IEEE/ACM 46th
International Conference on Software Engineering: Companion Proceedings
(ICSE-Companion), 2024, pp. 134–138.
- [9]M. Fernandez-Cortizas, M. Molina, P. Arias-Perez, R. Perez-Segui,
D. Perez-Saura, and P. Campoy, “Aerostack2: A software framework for
developing multi-robot aerial systems,” 2024. [Online]. Available:https://arxiv.org/abs/2303.18237
- [10]P. Foehn, E. Kaufmann, A. Romero, R. Penicka, S. Sun, L. Bauersfeld,
T. Laengle, G. Cioffi, Y. Song, A. Loquercio, and D. Scaramuzza,
“Agilicious: Open-source and open-hardware agile quadrotor for vision-based
flight,”Science Robotics, vol. 7, no. 67, p. eabl6259, 2022.
- [11]J. A. Preiss, W. Honig, G. S. Sukhatme, and N. Ayanian, “Crazyswarm: A large
nano-quadcopter swarm,” in2017 IEEE International Conference on
Robotics and Automation (ICRA), 2017, pp. 3299–3304.
- [12]F. Real, A. Torres-González, P. R. Soria, J. Capitán, and A. Ollero,
“Unmanned aerial vehicle abstraction layer: An abstraction layer to operate
unmanned aerial vehicles,”International Journal of Advanced Robotic
Systems, vol. 17, no. 4, pp. 1–13, 2020.
- [13]K. Mohta, M. Watterson, Y. Mulgaonkar, S. Liu, C. Qu, A. Makineni, K. Saulnier,
K. Sun, A. Zhu, J. Delmerico, D. Thakur, K. Karydis, N. Atanasov, G. Loianno,
D. Scaramuzza, K. Daniilidis, C. J. Taylor, and V. Kumar, “Fast, autonomous
flight in gps-denied and cluttered environments,”J. of Field
Robotics, vol. 35, no. 1, pp. 101–120, 2018.
- [14]T. Baca, M. Petrlik, M. Vrba, V. Spurny, R. Penicka, D. Hert, and M. Saska,
“The mrs uav system: Pushing the frontiers of reproducible research,
real-world deployment, and education with autonomous unmanned aerial
vehicles,”Journal of Intelligent & Robotic Systems, vol. 102,
no. 1, p. 26, 2021.
- [15]K. Xiao, S. Tan, G. Wang, X. An, X. Wang, and X. Wang, “Xtdrone: A
customizable multi-rotor uavs simulation platform,” in2020 4th
International Conference on Robotics and Automation Sciences (ICRAS), 2020,
pp. 55–61.
- [16]S. Zhou, L. Brunke, A. Tao, A. W. Hall, F. P. Bejarano, J. Panerati, and A. P.
Schoellig, “What is the impact of releasing code with publications?:
Statistics from the machine learning, robotics, and control communities,”IEEE Control Systems, vol. 44, no. 4, pp. 38–46, 2024.
- [17]J. Panerati, H. Zheng, S. Zhou, J. Xu, A. Prorok, and A. P. Schoellig,
“Learning to fly—a gym environment with pybullet physics for reinforcement
learning of multi-agent quadcopter control,” in2021 IEEE/RSJ
International Conference on Intelligent Robots and Systems (IROS), 2021, pp.
7512–7519.
- [18]M. Kulkarni, W. Rehberg, and K. Alexis, “Aerial gym simulator: A framework for
highly parallelized simulation of aerial robots,”IEEE Robotics and
Automation Letters, pp. 1–8, 2025.
- [19]Y. Song, S. Naji, E. Kaufmann, A. Loquercio, and D. Scaramuzza, “Flightmare: A
flexible quadrotor simulator,” inConference on Robot Learning, 2020.
- [20]S. Shah, D. Dey, C. Lovett, and A. Kapoor, “Airsim: High-fidelity visual and
physical simulation for autonomous vehicles,” inField and Service
Robotics, M. Hutter and R. Siegwart, Eds. Springer International Publishing, 2018, pp. 621–635.
- [21]S. Folk, J. Paulos, and V. Kumar, “Rotorpy: A python-based multirotor
simulator with aerodynamics for education and research,” 2023. [Online].
Available:https://arxiv.org/abs/2306.04485
- [22]J. L. Sanchez-Lopez, R. A. Suárez Fernández, H. Bavle, C. Sampedro,
M. Molina, J. Pestana, and P. Campoy, “Aerostack: An architecture and
open-source software framework for aerial robotics,” in2016 Int.
Conf. on Unmanned Aircraft Systems (ICUAS), 2016, pp. 332–341.
- [23]J. Martin and S. Esteban, “Ros-based multi-domain swarm framework for fast
prototyping,”Aerospace, vol. 12, no. 8, p. 702, 2025.
- [24]W. Honig, K. N. McGuire, and contributors, “IMRCLab / crazyswarm2,”https://github.com/IMRCLab/crazyswarm2, 2021.
- [25]E. Aljalbout, J. Xing, A. Romero, I. Akinola, C. R. Garrett, E. Heiden,
A. Gupta, T. Hermans, Y. Narang, D. Fox, D. Scaramuzza, and F. Ramos, “The
reality gap in robotics: Challenges, solutions, and best practices,”Annual Review of Control, Robotics, and Autonomous Systems, 2025.
- [26]S. Teetaert, W. Zhao, A. Loquercio, S. Zhou, L. Brunke, M. Schuck, W. Hönig,
J. Panerati, and A. P. Schoellig, “Advancing reproducibility, benchmarks,
and education with remote sim2real: Remote simulation to real robot
hardware,”IEEE Robotics & Automation Magazine, vol. 32, no. 1,
2025.
- [27]G. Shi, X. Shi, M. O’Connell, R. Yu, K. Azizzadenesheli, A. Anandkumar,
Y. Yue, and S.-J. Chung, “Neural lander: Stable drone landing control using
learned dynamics,” in2019 International Conference on Robotics and
Automation (ICRA), 2019, pp. 9784–9790.
- [28]N. Wirth, “A plea for lean software,”Computer, vol. 28, no. 2, 1995.
- [29]M. Sohan, T. Sai Ram, and C. V. Rami Reddy, “A review on yolov8 and its
advancements,” inData Intelligence and Cognitive Informatics, I. J.
Jacob, S. Piramuthu, and P. Falkowski-Gilski, Eds. Singapore: Springer Nature Singapore, 2024, pp. 529–545.
- [30]I. Vizzo, T. Guadagnino, B. Mersch, L. Wiesmann, J. Behley, and C. Stachniss,
“Kiss-icp: In defense of point-to-point icp – simple, accurate, and robust
registration if done the right way,”IEEE Robotics and Automation
Letters, vol. 8, no. 2, pp. 1029–1036, 2023.
