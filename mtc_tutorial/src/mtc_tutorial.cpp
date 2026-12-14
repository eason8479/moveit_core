#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

#include <vector>

// Linux 標準 Socket 標頭檔 (TCP)
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

// define global variable for "panda arm". If the arm are change, please change those as well
const std::string& arm_group_name = "panda_arm";
const std::string& hand_group_name = "hand";
const std::string& hand_frame = "panda_hand";

class MTCTaskNode{
    public:
        MTCTaskNode(const rclcpp::NodeOptions& options);

        rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

        void doTask();
        void setupPlanningScene();

    private:
        // Compose an MTC task from a series of stages.
        mtc::Task createTask();
        mtc::Task task_;
        rclcpp::Node::SharedPtr node_;
};

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface(){
    return node_->get_node_base_interface();
}

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
}

void MTCTaskNode::setupPlanningScene(){
    moveit_msgs::msg::CollisionObject object;
    object.id = "object";
    object.header.frame_id = "world";
    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    object.primitives[0].dimensions = { 0.1, 0.02 };

    geometry_msgs::msg::Pose pose;
    pose.position.x = -0.45;
    pose.position.y = 0.0;
    pose.position.z = 0.9;
    pose.orientation.w = 1.0;
    object.pose = pose;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObject(object);
}

void MTCTaskNode::doTask(){

    task_ = createTask();

    try{
        task_.init();
    }
    catch (mtc::InitStageException& e){
        RCLCPP_ERROR_STREAM(LOGGER, e);
        return;
    }

    if (!task_.plan(5)){
        RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
        return;
    }
    task_.introspection().publishSolution(*task_.solutions().front());

    auto result = task_.execute(*task_.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS){
        RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
        return;
    }

    return;
}

// A inbetween task, wich connect robot arm position from previouse one to next one
void connecting_action(
    const std::shared_ptr<mtc::solvers::PipelinePlanner>& sampling_planner,
    mtc::Task* task_ptr){

    auto sub_task = std::make_unique<mtc::stages::Connect> (
        "connect action",
        mtc::stages::Connect::GroupPlannerVector{ 
            { arm_group_name, sampling_planner },
            { hand_group_name, sampling_planner } 
        }
    );
    
    sub_task -> setTimeout(5.0);
    sub_task -> properties().configureInitFrom(mtc::Stage::PARENT);


    task_ptr -> add(std::move(sub_task));
    return;
}

void relative_action(
    const std::shared_ptr<mtc::solvers::CartesianPath>& cartesian_planner,
    mtc::Task* task_ptr,
    const std::string& relative_to,
    const double relative_x,
    const double relative_y,
    const double relative_z
    ){

    auto sub_task = std::make_unique<mtc::stages::MoveRelative>("relative move", cartesian_planner);

    sub_task->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    sub_task->setMinMaxDistance(0.1, 0.15);
    sub_task->setIKFrame(hand_frame);
    //sub_task->properties().set("marker_ns", "lift_object");

    // Set relative move direction
    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = relative_to;
    vec.vector.x = relative_x;
    vec.vector.y = relative_y;
    vec.vector.z = relative_z;
    
    sub_task->setDirection(vec);
    task_ptr -> add(std::move(sub_task));
}


void close_hand(
    const std::vector<std::string> hand_collision_name,
    const std::string object_name,
    const std::shared_ptr<mtc::solvers::JointInterpolationPlanner>& interpolation_planner,
    mtc::Task* task_ptr,
    mtc::Stage** attach_object_stage = nullptr
    ){

    // 1. allow collision
    {
        auto sub_task_1 = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
        sub_task_1 -> allowCollisions(object_name, hand_collision_name, true);
        task_ptr -> add(std::move(sub_task_1));
    }
    
    // 2. close hand
    {
        auto sub_task_2 = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
        sub_task_2 -> setGroup(hand_group_name);
        sub_task_2 -> setGoal("close");

        task_ptr -> add(std::move(sub_task_2));
    }

    // 3. attach object
    {
        auto sub_task_3 = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
        sub_task_3 -> attachObject(object_name, hand_frame);
        *attach_object_stage = sub_task_3.get();
        task_ptr -> add(std::move(sub_task_3));
    }

    return;
}

void open_hand(
    const std::vector<std::string> hand_collision_name,
    const std::shared_ptr<mtc::solvers::JointInterpolationPlanner>& interpolation_planner,
    mtc::Task* task_ptr,
    std::optional<std::string> object_name = std::nullopt
    ){
    
    // 1. open hand (no matter what)
    {
        auto sub_task_1 = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
        sub_task_1 -> setGroup(hand_group_name);
        sub_task_1 -> setGoal("open");

        task_ptr -> add(std::move(sub_task_1));
    }

    // only do 2 & 3 when there's input object_name
    if (object_name.has_value()){
        std::string target_object_name = *object_name;
        {
            auto sub_task_2 = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
            sub_task_2 -> allowCollisions(target_object_name, hand_collision_name, false);
            task_ptr -> add(std::move(sub_task_2));
        }

        {
            auto sub_task_3 = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
            sub_task_3 -> detachObject(target_object_name, hand_frame);
            task_ptr -> add(std::move(sub_task_3));
        }
    }

    return;
}

void gen_grasp_pose(
    const std::string object_name,
    mtc::Stage* state_ptr,
    mtc::Task* task_ptr
    ){
    // Sample grasp pose
    auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");

    stage -> properties().configureInitFrom(mtc::Stage::PARENT);
    stage -> properties().set("marker_ns", "grasp_pose");
    stage -> setPreGraspPose("open"); // grasp is from "open" to "close", so "pre-pose" == "open"
    stage -> setObject(object_name);
    stage -> setAngleDelta(M_PI / 12);
    stage -> setMonitoredStage(state_ptr);  // Hook into current state

    Eigen::Isometry3d grasp_frame_transform;
    Eigen::Quaterniond q = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()) *
                            Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) *
                            Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ());
    grasp_frame_transform.linear() = q.matrix();
    grasp_frame_transform.translation().z() = 0.1;

    // Compute IK
    auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
    wrapper -> setMaxIKSolutions(8);
    wrapper -> setMinSolutionDistance(1.0);
    wrapper -> setIKFrame(grasp_frame_transform, hand_frame);
    wrapper -> properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
    wrapper -> properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });

    task_ptr -> add(std::move(wrapper));
    return;
}

void gen_place_pose(
    const std::string object_name,
    mtc::Stage* state_ptr,
    mtc::Task* task_ptr
    ){
    // Sample place pose
    auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
    stage -> properties().configureInitFrom(mtc::Stage::PARENT);
    stage -> properties().set("marker_ns", "place_pose");
    stage -> setObject(object_name);

    geometry_msgs::msg::PoseStamped target_pose_msg;
    target_pose_msg.header.frame_id = "world";
    target_pose_msg.pose.position.x = 0.45;
    target_pose_msg.pose.position.y = 0.0;
    target_pose_msg.pose.position.z = 0.9;
    target_pose_msg.pose.orientation.w = 1.0;
    stage -> setPose(target_pose_msg);
    stage -> setMonitoredStage(state_ptr);  // Hook into attach_object_stage

    // Compute IK
    auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
    wrapper -> setMaxIKSolutions(2);
    wrapper -> setMinSolutionDistance(1.0);
    wrapper -> setIKFrame("object");
    wrapper -> properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
    wrapper -> properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });

    task_ptr -> add(std::move(wrapper));
    return;
}


mtc::Task MTCTaskNode::createTask(){
    mtc::Task task;
    mtc::Task* task_ptr = &task;

    task.stages()->setName("demo task");
    task.loadRobotModel(node_);

    // name of the hand for enable/disable collision
    const std::vector<std::string> hand_collision_name = 
        task.getRobotModel()
        ->getJointModelGroup(hand_group_name)
        ->getLinkModelNamesWithCollisionGeometry();

    // Set task properties
    task.setProperty("group", arm_group_name);
    task.setProperty("eef", hand_group_name);
    task.setProperty("ik_frame", hand_frame);

    // Disable warnings for this line, as it's a variable that's set but not used in this example
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wunused-but-set-variable"
    mtc::Stage* current_state_ptr = nullptr;  // Forward current_state on to grasp pose generator
    #pragma GCC diagnostic pop

    auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
    current_state_ptr = stage_state_current.get();
    task.add(std::move(stage_state_current));

    const std::shared_ptr<mtc::solvers::PipelinePlanner>& sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    const std::shared_ptr<mtc::solvers::JointInterpolationPlanner>& interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    const std::shared_ptr<mtc::solvers::CartesianPath>& cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(1.0);
    cartesian_planner->setMaxAccelerationScalingFactor(1.0);
    cartesian_planner->setStepSize(.01);

    // pre-action step, open arm + move to the first pose (with connecting_action)
    open_hand(
        hand_collision_name,
        interpolation_planner,
        task_ptr
    );

    connecting_action(
        sampling_planner,
        task_ptr
    );


    // grasp start
    mtc::Stage* attach_object_stage = nullptr;  // Forward attach_object_stage to place pose generator

    relative_action(
        cartesian_planner,
        task_ptr,
        /*relative_to = */hand_frame,
        /*relative_x =*/ 0.0,
        /*relative_y =*/ 0.0,
        /*relative_z =*/ 1.0
    );


    gen_grasp_pose(
        "object",
        current_state_ptr,
        task_ptr
    );

    close_hand(
        hand_collision_name,
        /*object_name =*/ "object",
        interpolation_planner,
        task_ptr,
        &attach_object_stage
    );

    relative_action(
        cartesian_planner,
        task_ptr,
        /*relative_to = */"world",
        /*relative_x =*/ 0.0,
        /*relative_y =*/ 0.0,
        /*relative_z =*/ 1.0
    );
    // grasp end

    connecting_action(
        sampling_planner,
        task_ptr
    );


    // place start
    gen_place_pose(
        "object",
        attach_object_stage,
        task_ptr
    );
    
    open_hand(
        hand_collision_name,
        interpolation_planner,
        task_ptr,
        /*object_name =*/ "object"
    );

    relative_action(
        cartesian_planner,
        task_ptr,
        /*relative_to = */hand_frame,
        /*relative_x =*/ 0.0,
        /*relative_y =*/ 0.0,
        /*relative_z =*/ -1.0
    );
    // place end

    // return hand to home
    {
        auto stage = std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setGoal("ready");
        task.add(std::move(stage));
    }

    return task;
}


// 封裝一個等待 TCP 訊號的函式
void waitForTcpSignal(int port) {
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("tcp_wait"), "無法建立 Socket");
        return;
    }

    // 允許 Port 重複使用，避免程式重啟時出現 Address already in use 錯誤
    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY; // 監聽所有網卡介面
    address.sin_port = htons(port);

    if (bind(server_fd, (struct sockaddr*)&address, sizeof(address)) < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("tcp_wait"), "Bind Port %d 失敗", port);
        close(server_fd);
        return;
    }

    if (listen(server_fd, 1) < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("tcp_wait"), "Listen 失敗");
        close(server_fd);
        return;
    }

    //RCLCPP_INFO(rclcpp::get_logger("tcp_wait"), "正在等待 TCP 連線 (Port: %d)，請傳送 '%s' 以啟動任務...", port, expected_cmd.c_str());

    while (rclcpp::ok()) {
        sockaddr_in client_addr{};
        socklen_t addrlen = sizeof(client_addr);
        
        // 程式會停在這裡，直到有外部 TCP 連入
        int client_socket = accept(server_fd, (struct sockaddr*)&client_addr, &addrlen);
        if (client_socket < 0) {
            continue;
        }

        char buffer[1024] = {0};
        ssize_t valread = read(client_socket, buffer, sizeof(buffer) - 1);
        
        if (valread > 0) {
            std::string received(buffer);
            
            RCLCPP_INFO(rclcpp::get_logger("tcp_wait"), "收到啟動訊號！準備執行 MTC 任務。");
                
            // 禮貌性回覆一個 OK 給發送端（可選）
            std::string reply = "OK\n";
            send(client_socket, reply.c_str(), reply.length(), 0);
            
            close(client_socket);
            break; // 跳出迴圈，結束等待


            /*
            // 檢查收到的訊息是否包含預期指令（用 find 可忽略換行符號 \n 或 \r\n）
            if (received.find(expected_cmd) != std::string::npos) {
                RCLCPP_INFO(rclcpp::get_logger("tcp_wait"), "收到啟動訊號！準備執行 MTC 任務。");
                
                // 禮貌性回覆一個 OK 給發送端（可選）
                std::string reply = "OK\n";
                send(client_socket, reply.c_str(), reply.length(), 0);
                
                close(client_socket);
                break; // 跳出迴圈，結束等待
            } else {
                RCLCPP_WARN(rclcpp::get_logger("tcp_wait"), "收到未知指令: %s (繼續等待中)", received.c_str());
            }
            */
        }
        close(client_socket);
    }

    close(server_fd);
}




int main(int argc, char** argv){
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);

    auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
    rclcpp::executors::MultiThreadedExecutor executor;

    auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
        executor.add_node(mtc_task_node->getNodeBaseInterface());
        executor.spin();
        executor.remove_node(mtc_task_node->getNodeBaseInterface());
    });

    mtc_task_node->setupPlanningScene();

    /*在這裡等待*/
    //waitForTcpSignal(5005);

    // 收到訊號後，若 ROS 仍在正常運作則繼續執行
    if (rclcpp::ok()) {
        mtc_task_node->doTask();
    }

    spin_thread->join();
    rclcpp::shutdown();
    return 0;
}
