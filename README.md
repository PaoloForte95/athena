<h1 align="center">ATHENA</h1>

<p align="center">
  <img height="300" src="doc/logo.png" />
</p>

# Athena

Athena is a neurosymbolic task planning framework for robots, built on ROS 2 and Behavior Trees. It combines symbolic knowledge with a large language model to build planning models automatically, and then plans and dispatches the task on the robot(s).

<h1 align="center">Overview</h1>

# How it works

1. **Knowledge.** Athena draws on *Metis*, an ontology-based planning knowledge graph. For each task, it extracts a smaller *task graph* that defines the object types, predicates, and candidate actions allowed for that task.
2. **Robot capabilities.** The robot description (URDF) is analyzed to keep only the actions the robot can actually perform.
3. **Model generation.** The structure of the PDDL domain, and the objects and initial state of the PDDL problem, are built directly from the knowledge graph and the scene graph. A language model fills in only the preconditions and effects of each action and the goal of the task. Every output is checked against the allowed vocabulary and generated again if it is not valid.
4. **Planning and execution.** The model is solved with a classical planner, and the plan is disptached through Behavior Trees with monitoring, recovery, and replanning.

# Main features

* Generates PDDL domain and problem files from a task instruction.
* Computes execution plans for problems defined in PDDL 3.1 and HDDL 1.0.
* Computes totally ordered, partially ordered, and concurrent plans.
* Plans and dispatches actions using Behavior Trees.
* Monitors execution and supports recovery and replanning.
* Works with different large language models.


<h1 align="center">Dependencies</h1>

# ROS2 
Install [ROS2](https://docs.ros.org/#ros-for-beginners) Jazzy following the instruction provided at this [link](https://docs.ros.org/en/jazzy/).

# Initial Dependencies
```
$ sudo apt install libabsl-dev cmake clang g++ ros-jazzy-bondcpp ros-jazzy-bond ros-jazzy-behaviortree-cpp ros-jazzy-nav2-msgs ros-jazzy-moveit-msgs ros-jazzy-control-msgs
```
# Protobuf
Install [Protobuf](https://protobuf.dev/), by running the following commands:
```
$ git clone https://github.com/protocolbuffers/protobuf
$ cd protobuf
$ mkdir build && cd build
$ cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -Dprotobuf_BUILD_TESTS=OFF \
  -Dprotobuf_FORCE_FETCH_DEPENDENCIES=ON \
  -DCMAKE_INSTALL_PREFIX=$HOME/opt/protobuf
$ make -j$(nproc)
$ make install
```

# PDDL4j
Clone and build PDDL4J. It is not necessary to build it inside the ROS 2 workspace.
```
$ git clone https://github.com/PaoloForte95/pddl4j
$ cd pddl4j
$ git checkout devel
$ ./gradlew build -PnoCheckStyle -PnoTest
```
If you encounter issues related to the Java version, update the distributionUrl in the gradle-wrapper.properties file according to your java version. You can check the Compatibility Matrix [here] (https://docs.gradle.org/current/userguide/compatibility.html):
```
distributionUrl=https\://services.gradle.org/distributions/<compatible_gradle_version>-bin.zip
```

# Metis
Metis is the knowlege part of the system. It used to store possible actions, predicates, and types used also for some definitions use din the planning formualtion
Clone and build Metis.  It is not necessary to build it inside the ROS 2 workspace.
```
git clone https://github.com/PaoloForte95/Metis.git
```

Then to run the first time the definition from Metis, run


<h1 align="center">Installation</h1>

Create a ros2 workspace. Replace <ROS2-WS> with a fancy name.
```
$ mkdir -p ~/<ROS2-WS>/src
$ cd ~/<ROS2-WS>/src
```
Clone the common interface package
```
$ git clone https://github.com/PaoloForte95/common_interfaces.git
```

Clone the Athena repository:
```
$ git clone https://github.com/PaoloForte95/athena.git
```
Copy the generated PDDL4J JAR file into the Athena protobuf library directory:
```
$ mkdir ~/<ROS2-WS>/src/athena/planning/athena_planning_core/lib/
$ cp <path/to/pddl4j>/build/libs/pddl4j-4.0.0.jar ~/<ROS2-WS>/src/athena/planning/athena_planning_core/lib/
$ cp <path/to/pddl4j>/build/libs/pddl4j-4.0.0.jar ~/<ROS2-WS>/src/athena/planning/athena_protobuf/lib/
```
Build the task planner executable, which invokes the Java code for parsing planning problems and computing execution plans:
```
$ cd ~/<ROS2-WS>/src/athena/planning/athena_planning_core/
$ chmod +x gradlew
$ ./gradlew build
$ cp build/libs/athena_planning_core-0.1.0.jar ../athena_protobuf/lib/
$ cd ../athena_protobuf/
$ chmod +x gradlew
$ ./gradlew build
```
If you encounter issues related to the Java version, update the distributionUrl in the gradle-wrapper.properties file according to your java version. 

This process generates an executable JAR file named task_planner in athena_planner/Planners. This executable is used to compute execution plans.

The parsing logic and the concurrent-plan generation code are located in athena_planning_core. Any modification to this component requires rebuilding the project.

Finally, build the ROS 2 workspace using colcon
```
cd ~/<ROS2-WS>
$ colcon build --packages-up-to athena
```

Add the path to your bashrc
```
echo "source <path/to/athena/workspace>/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

# Python Virtual Environment (Optional)
If you plan to use Athena's language model features, you need to set up a Python virtual environment. To create a python virtual environment, follow the instruction
<a href="https://docs.python.org/3/library/venv.html">here</a>. 

Activate the environment:
```
source <path/to/venv/bin/activate>
```
Install the required dependencies:
```
pip install openai "opencv-python==4.10.0.84" google-genai pillow pyyaml setuptools ollama jinja2 typeguard
```

# Set up for api keys.
These keys are required for the language model features <br> 
Add the following lines to your .bashrc:
```
export OPEN_API_KEY="your_api_key_here"
export GEMINI_API_KEY="your_api_key_here"
```


<h1 align="center">Planning</h1>

To compute a plan

1) In one terminal, launch the planner:
```
ros2 launch athena_launch planning_launch.py
```
2) In a new terminal, publish a planning problem:
```
ros2 topic pub --once /start_bt athena_msgs/msg/PlanningProblem \
  "{planning_domain: <path/to/domain/file>, planning_problem: <path/to/problem/file>}"
```

<h1 align="center"> Generation & Planning</h1>

1) In one terminal, launch the planner:
```
ros2 launch athena_launch planning_launch.py

```
2) In a new terminal, run the knowldege graph:
```
```
3) In a new terminal, run the instruction publisher:
```
python3 src/athena/bringup/publish_instruction.py
```
And type the instruction, i.e., the task for the robot to execute



