#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/DisplayRobotState.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <moveit_msgs/AttachedCollisionObject.h>
#include <moveit_msgs/CollisionObject.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <vector>
#include <cmath> // M_PI için
#include <moveit/robot_state/conversions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <algorithm> // std::max için

// YARDIMCI FONKSİYON: Eklem yörüngesini (Joint Trajectory) Kartesyen yörüngeye dönüştürür
std::vector<geometry_msgs::Pose> convertJointPathToPosePath(
    const moveit_msgs::RobotTrajectory& trajectory,
    moveit::planning_interface::MoveGroupInterface& move_group,
    const robot_state::JointModelGroup* joint_model_group)
{
    std::vector<geometry_msgs::Pose> pose_path;
    // Mevcut robot durumu alınır (State manipülasyonu için)
    robot_state::RobotState state = *move_group.getCurrentState();
    const std::string& eef_link = move_group.getEndEffectorLink();

    for (const auto& point : trajectory.joint_trajectory.points)
    {
        state.setJointGroupPositions(joint_model_group, point.positions);
        const Eigen::Isometry3d& eef_transform = state.getGlobalLinkTransform(eef_link);

        geometry_msgs::Pose pose;
        tf2::convert(eef_transform, pose);

        pose_path.push_back(pose);
    }
    return pose_path;
}

// ----------------------------------------------------------------------
// KARE ÇİZME FONKSİYONU
// ----------------------------------------------------------------------
double drawSquare(
    moveit::planning_interface::MoveGroupInterface& move_group,
    moveit_visual_tools::MoveItVisualTools& visual_tools,
    const geometry_msgs::Pose& start_pose,
    const robot_state::JointModelGroup* joint_model_group,
    const double side_length,
    const double z_offset)
{
    ROS_INFO_NAMED("robot_kol", "--- KARE CIZIMI baslatiliyor (Kenar: %f m) ---", side_length);
    std::vector<geometry_msgs::Pose> waypoints;
    geometry_msgs::Pose current_pose = start_pose;
    current_pose.position.z += z_offset;
    
    // 1. Köşe (Başlangıç)
    waypoints.push_back(current_pose); 

    // 2. Köşe (Y ekseninde ilerle)
    current_pose.position.y += side_length;
    waypoints.push_back(current_pose);

    // 3. Köşe (X ekseninde ilerle)
    current_pose.position.x += side_length;
    waypoints.push_back(current_pose);

    // 4. Köşe (Y ekseninde geri gel)
    current_pose.position.y -= side_length;
    waypoints.push_back(current_pose);

    // 5. Köşe (Başlangıç noktasına geri gelmek için X ekseninde geri gel)
    current_pose.position.x -= side_length;
    waypoints.push_back(current_pose);

    // Planlama
    moveit_msgs::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.01; // 1 cm adım

    double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
    
    if (fraction > 0.95)
    {
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        my_plan.trajectory_ = trajectory;
        move_group.execute(my_plan);

        // Görselleştirme
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(trajectory, move_group, joint_model_group);
        visual_tools.publishPath(pose_path, rvt::RED, rvt::MEDIUM);
        visual_tools.trigger();
    }
    return fraction;
}

// ----------------------------------------------------------------------
// ELIPS ÇİZME FONKSİYONU
// ----------------------------------------------------------------------
double drawEllipse(
    moveit::planning_interface::MoveGroupInterface& move_group,
    moveit_visual_tools::MoveItVisualTools& visual_tools,
    const geometry_msgs::Pose& center_pose,
    const robot_state::JointModelGroup* joint_model_group,
    const double a_axis, // X ekseni yarıçapı
    const double b_axis, // Y ekseni yarıçapı
    const double z_offset)
{
    ROS_INFO_NAMED("robot_kol", "--- ELIPS CIZIMI baslatiliyor (Eksenler: a=%f, b=%f m) ---", a_axis, b_axis);
    std::vector<geometry_msgs::Pose> waypoints;
    geometry_msgs::Pose current_pose = center_pose;
    current_pose.position.z += z_offset;
    
    // 60 waypoint kullanılarak elips oluştur
    const int num_points = 60; 
    
    for (int i = 0; i <= num_points; ++i)
    {
        double angle = i * (2.0 * M_PI / num_points);
        geometry_msgs::Pose target_pose = current_pose;
        
        // Elips Formülü: X = a * cos(t), Y = b * sin(t)
        target_pose.position.x = center_pose.position.x + a_axis * cos(angle);
        target_pose.position.y = center_pose.position.y + b_axis * sin(angle);
        target_pose.orientation = center_pose.orientation;
        
        waypoints.push_back(target_pose);
    }
    
    // Planlama
    moveit_msgs::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.005; // 5 mm adım

    double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    if (fraction > 0.95)
    {
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        my_plan.trajectory_ = trajectory;
        move_group.execute(my_plan);

        // Görselleştirme
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(trajectory, move_group, joint_model_group);
        visual_tools.publishPath(pose_path, rvt::BLUE, rvt::MEDIUM);
        visual_tools.trigger();
    }
    return fraction;
}

// ----------------------------------------------------------------------
// ÖZEL YÖRÜNGE: ARCHIMEDEAN SPİRAL (Sarmal) ÇİZME FONKSİYONU
// ----------------------------------------------------------------------
double drawSpiral(
    moveit::planning_interface::MoveGroupInterface& move_group,
    moveit_visual_tools::MoveItVisualTools& visual_tools,
    const geometry_msgs::Pose& center_pose,
    const robot_state::JointModelGroup* joint_model_group,
    const double revolutions, // Kaç tur dönecek
    const double max_radius,  // Maksimum yarıçap
    const double z_offset)
{
    ROS_INFO_NAMED("robot_kol", "--- SPIRAL CIZIMI baslatiliyor (Tur: %f, Max Yaricap: %f m) ---", revolutions, max_radius);
    std::vector<geometry_msgs::Pose> waypoints;
    geometry_msgs::Pose current_pose = center_pose;
    current_pose.position.z += z_offset;

    const int num_points = 150; // Yüksek çözünürlük

    for (int i = 0; i <= num_points; ++i)
    {
        double angle = i * (revolutions * 2.0 * M_PI / num_points); // Toplam açı
        
        // SPİRAL FORMÜLÜ: r = a * t
        // Burada 'a', spiralin ne kadar hızlı açıldığını belirler. 
        // a = Max Yarıçap / Toplam Açı
        double a_constant = max_radius / (revolutions * 2.0 * M_PI);
        double radius = a_constant * angle;

        geometry_msgs::Pose target_pose = current_pose;
        
        // Kutupsal koordinatları Kartesyen'e çevir
        target_pose.position.x = center_pose.position.x + radius * cos(angle);
        target_pose.position.y = center_pose.position.y + radius * sin(angle);
        target_pose.orientation = center_pose.orientation;
        
        waypoints.push_back(target_pose);
    }
    
    // Planlama
    moveit_msgs::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.005; 

    double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    if (fraction > 0.95)
    {
        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        my_plan.trajectory_ = trajectory;
        move_group.execute(my_plan);

        // Görselleştirme
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(trajectory, move_group, joint_model_group);
        visual_tools.publishPath(pose_path, rvt::ORANGE, rvt::MEDIUM);
        visual_tools.trigger();
    }
    return fraction;
}

// ----------------------------------------------------------------------
// ANA DÖNGÜ
// ----------------------------------------------------------------------
int main(int argc, char** argv)
{
    ros::init(argc, argv, "cember_ciz_node");
    ros::NodeHandle nh;
    ros::AsyncSpinner spinner(1);
    spinner.start();

    static const std::string PLANNING_GROUP = "robot_arm";
    moveit::planning_interface::MoveGroupInterface move_group(PLANNING_GROUP);
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    const robot_state::JointModelGroup* joint_model_group =
        move_group.getCurrentState()->getJointModelGroup(PLANNING_GROUP);

    namespace rvt = rviz_visual_tools;
    moveit_visual_tools::MoveItVisualTools visual_tools("base_link");
    
    visual_tools.deleteAllMarkers();
    Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
    text_pose.translation().z() = 1.0;
    visual_tools.publishText(text_pose, "Robot Kol Coklu Yörünge Cizimi", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    ROS_INFO_NAMED("robot_kol", "Hazir: %s", move_group.getEndEffectorLink().c_str());

    // 1. GÜVENLİ BAŞLANGIÇ POZISYONUNA GIDILIYOR.
    ROS_INFO_NAMED("robot_kol", "1. Güvenli başlangıç eklem hedefine gidiliyor...");
    std::vector<double> joint_group_positions(joint_model_group->getVariableCount());
    
    // Başlangıç pozisyonu (robotun çalışma alanının ortası)
    joint_group_positions[0] = 0.0;     
    joint_group_positions[1] = -0.5;    
    joint_group_positions[2] = 1.0;     
    joint_group_positions[3] = 0.5;     
    joint_group_positions[4] = 0.0;     

    move_group.setJointValueTarget(joint_group_positions);
    moveit::planning_interface::MoveGroupInterface::Plan initial_plan;
    bool success = (move_group.plan(initial_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

    if (success)
    {
        move_group.execute(initial_plan);
        ROS_INFO_NAMED("robot_kol", "Baslangic pozisyonu BASARILI.");
        ros::Duration(1.0).sleep();
    }
    else
    {
        ROS_ERROR_NAMED("robot_kol", "BASLANGIC POZISYONU PLANLAMASI BASARISIZ. Durduruluyor.");
        ros::shutdown();
        return 1;
    }

    // --- ORTAK PARAMETRELER VE MERKEZ POZİSYONU ---
    geometry_msgs::Pose initial_pose = move_group.getCurrentPose().pose;
    // Çizim merkezini robotun mevcut pozisyonunun 5 cm altına al
    initial_pose.position.z -= 0.05; 
    
    const double base_radius = 0.03; // 3 cm yarıçap / kenar uzunluğu
    const int num_circle_iterations = 3; // Çemberi 3 kez tekrarla
    int iteration_count = 0;
    
    // Hız ayarı ve planlama süresi
    move_group.setMaxVelocityScalingFactor(0.3); 
    move_group.setPlanningTime(10.0);

    // --- 1. ÇEMBER ÇİZİMİ (Soru 1'in tekrarı) ---
    ROS_INFO_NAMED("robot_kol", "2.1: CEMBER CIZIMI baslatiliyor (Yaricap: %f m) (3 kez)", base_radius);
    while (ros::ok() && iteration_count < num_circle_iterations)
    {
        std::vector<geometry_msgs::Pose> waypoints;
        geometry_msgs::Pose current_pose = move_group.getCurrentPose().pose;
        waypoints.push_back(current_pose); 
        
        for (double angle = (2 * M_PI / 60.0); angle <= 2 * M_PI; angle += (2 * M_PI / 60.0))
        {
            geometry_msgs::Pose target_pose = initial_pose; 
            target_pose.position.x = initial_pose.position.x + base_radius * cos(angle);
            target_pose.position.y = initial_pose.position.y + base_radius * sin(angle);
            target_pose.orientation = initial_pose.orientation;
            waypoints.push_back(target_pose);
        }

        moveit_msgs::RobotTrajectory trajectory;
        double fraction = move_group.computeCartesianPath(waypoints, 0.005, 0.0, trajectory);

        ROS_INFO_NAMED("robot_kol", "Çember Yolu (%d/%d) Basari Orani: %f%%", iteration_count + 1, num_circle_iterations, fraction * 100.0);

        if (fraction > 0.95)
        {
            std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(trajectory, move_group, joint_model_group);
            visual_tools.publishPath(pose_path, rvt::GREEN, rvt::MEDIUM);
            visual_tools.trigger(); 
            
            initial_plan.trajectory_ = trajectory;
            move_group.execute(initial_plan);
            iteration_count++;
        } else {
             ROS_ERROR_NAMED("robot_kol", "Cember planlama basarisiz. Durduruluyor.");
             break;
        }
    }
    
    ros::Duration(1.0).sleep();

    // --- 2. KARE ÇİZİMİ ---
    // Kareyi, Çemberin bittiği yerden 5 cm yana (Y ekseninde) kaydır
    geometry_msgs::Pose square_start_pose = initial_pose;
    square_start_pose.position.y += 0.05; // Çemberin sağında başla
    double square_fraction = drawSquare(move_group, visual_tools, square_start_pose, joint_model_group, base_radius * 1.5, 0.0);
    
    ROS_INFO_NAMED("robot_kol", "Kare Çizimi Tamamlandi. Basari Orani: %f%%", square_fraction * 100.0);
    ros::Duration(1.0).sleep();

    // --- 3. ELIPS ÇİZİMİ ---
    // Elipsi, Karenin bittiği yerden 5 cm daha yana kaydır
    geometry_msgs::Pose ellipse_center_pose = square_start_pose;
    ellipse_center_pose.position.y += 0.08; 
    
    // Eksenler: X=3cm, Y=5cm
    double ellipse_fraction = drawEllipse(move_group, visual_tools, ellipse_center_pose, joint_model_group, base_radius, base_radius * 1.66, 0.0); 
    
    ROS_INFO_NAMED("robot_kol", "Elips Çizimi Tamamlandi. Basari Orani: %f%%", ellipse_fraction * 100.0);
    ros::Duration(1.0).sleep();

    // --- 4. ÖZEL YÖRÜNGE: ARCHIMEDEAN SPIRAL ÇİZİMİ ---
    // Spiral merkezini, Elipsin bittiği yerden 5 cm daha yana kaydır ve biraz yukarı kaldır
    geometry_msgs::Pose spiral_center_pose = ellipse_center_pose;
    spiral_center_pose.position.y += 0.08; 
    spiral_center_pose.position.z += 0.03; // Z ekseninde biraz yükselt
    
    // Parametreler: 2 tur, Max Yarıçap 4 cm
    double spiral_fraction = drawSpiral(move_group, visual_tools, spiral_center_pose, joint_model_group, 2.0, 0.04, 0.0); 

    ROS_INFO_NAMED("robot_kol", "Spiral Çizimi Tamamlandi. Basari Orani: %f%%", spiral_fraction * 100.0);
    ros::Duration(1.0).sleep();
    
    // Son: Robotu başlangıç pozisyonuna geri getir.
    move_group.setJointValueTarget(joint_group_positions);
    moveit::planning_interface::MoveGroupInterface::Plan return_plan;
    if (move_group.plan(return_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS)
    {
        move_group.execute(return_plan);
    }

    ROS_INFO_NAMED("robot_kol", "Tüm yörüngeler tamamlandi. Program sonlandiriliyor.");
    
    ros::shutdown();
    return 0;
}

