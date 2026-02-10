#include <ros/ros.h>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/RobotTrajectory.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

#include <vector>
#include <cmath>
#include <moveit/robot_state/conversions.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <ros/duration.h>

// -----------------------------------------------------------------------------------
// YARDIMCI FONKSİYON: JointTrajectory → Pose Path dönüşümü (RViz'de çizim için)
// -----------------------------------------------------------------------------------
std::vector<geometry_msgs::Pose> convertJointPathToPosePath(
    const moveit_msgs::RobotTrajectory& trajectory,
    moveit::planning_interface::MoveGroupInterface& move_group,
    const robot_state::JointModelGroup* joint_model_group)
{
    std::vector<geometry_msgs::Pose> pose_path;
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

// -----------------------------------------------------------------------------------
// YARDIMCI FONKSİYON: Küçük Z hareketi (Dikey hareket için Kartezyen yol)
// -----------------------------------------------------------------------------------
bool move_z_offset(moveit::planning_interface::MoveGroupInterface& move_group, double z_offset) {
    std::vector<geometry_msgs::Pose> waypoints;
    geometry_msgs::Pose current_pose = move_group.getCurrentPose().pose;

    geometry_msgs::Pose target_pose = current_pose;
    target_pose.position.z += z_offset;

    waypoints.push_back(target_pose);

    moveit_msgs::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.005; // 5 mm çözünürlük

    double fraction = move_group.computeCartesianPath(
        waypoints, eef_step, jump_threshold, trajectory);

    if (fraction > 0.95) {
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;
        return (move_group.execute(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
    }
    ROS_ERROR_NAMED("robot_kol", "Z-Offset hareketi BASARISIZ! Planlama orani: %.1f%%", fraction * 100.0);
    return false;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "cember_kare_elips_sonsuzluk_node");
    ros::NodeHandle nh;
    ros::AsyncSpinner spinner(1);
    spinner.start();

    static const std::string PLANNING_GROUP = "robot_arm";
    moveit::planning_interface::MoveGroupInterface move_group(PLANNING_GROUP);
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
    // KRİTİK EKLEME: Gazebo'dan eklem pozisyonlarının MoveIt!'e ulaşması için bekleme süresi
    // Bu, "Invalid Trajectory: start point deviates..." hatasını çözmek için gereklidir.
    ROS_INFO_NAMED("robot_kol", "Gazebo ile senkronize ediliyor. 2 saniye bekleniyor...");
    ros::Duration(2.0).sleep();

    const robot_state::JointModelGroup* joint_model_group =
        move_group.getCurrentState()->getJointModelGroup(PLANNING_GROUP);

    namespace rvt = rviz_visual_tools;
    moveit_visual_tools::MoveItVisualTools visual_tools("base_link");
    visual_tools.deleteAllMarkers();

    Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
    text_pose.translation().z() = 1.0;
    visual_tools.publishText(text_pose, "Robot Kol Cember, Kare, Elips ve Sonsuzluk Ciziyor", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    // Robot hızı ve planlama süresi ayarları
    move_group.setMaxVelocityScalingFactor(0.15); // Hız %15'te tutuluyor
    move_group.setPlanningTime(10.0);

    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success;

    const double jump_threshold = 0.0;
    const double eef_step = 0.005; // 5 mm çözünürlük
    const double z_lift = 0.01; // Dikey hareket mesafesi (10 mm)

    // *** TÜM GEOMETRİK BOYUTLAR ***
    double circle_radius = 0.032; // Çember yarıçapı 3.2 cm
    double square_half_side = 0.022; // Kare kenarının yarısı (4.4 cm kenar)
    double ellipse_a = 0.035;    // Elips yarı-büyük eksen (X yönü, 3.5 cm)
    double ellipse_b = 0.025;    // Elips yarı-küçük eksen (Y yönü, 2.5 cm)

    // Sonsuzluk İşareti (Figure-8) için yeni ve KÜÇÜLTÜLMÜŞ parametreler (V4)
    // Lemniskat Formülü: x(t) = A*sin(t), y(t) = B*sin(t)cos(t)
    double infinity_a = 0.035;   // Sonsuzluk X genliği (3.5 cm, Önceki 4.0 cm'den küçüldü)
    double infinity_b = 0.020;   // Sonsuzluk Y genliği (2.0 cm, Önceki 2.5 cm'den küçüldü)


    // -----------------------------------------------------------------------------------
    // I. GÜVENLİ BAŞLANGIÇ POZU (Çizimin merkezi, havada)
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "1. Guvenli baslangic pozisyonuna (merkez/hava) gidiliyor...");
    visual_tools.publishText(text_pose, "Baslangic Pozisyonu", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    std::vector<double> safe_start_joint_positions(joint_model_group->getVariableCount());
    safe_start_joint_positions[0] = -2.6;
    safe_start_joint_positions[1] = -0.785;
    safe_start_joint_positions[2] = -1.57;
    safe_start_joint_positions[3] = 1.0;
    safe_start_joint_positions[4] = 0.0;

    move_group.setJointValueTarget(safe_start_joint_positions);
    success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

    if (success)
    {
        move_group.execute(my_plan);
        ROS_INFO_NAMED("robot_kol", "Baslangic pozisyonu BASARILI.");
        ros::Duration(1.0).sleep();
    }
    else
    {
        ROS_ERROR_NAMED("robot_kol", "Baslangic pozisyonu BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    // Çizimin merkezi (bu noktada Z zaten yüksektir)
    geometry_msgs::Pose center_pose_lifted = move_group.getCurrentPose().pose;
    double center_x = center_pose_lifted.position.x;
    double center_y = center_pose_lifted.position.y;
    double center_z_surface = center_pose_lifted.position.z - z_lift; // Çizim yüzeyi Z'si
    geometry_msgs::Quaternion fixed_orientation = center_pose_lifted.orientation;

    // ===============================================================================
    // ÇEMBER ÇİZİMİ (1. ŞEKİL)
    // ===============================================================================

    // -----------------------------------------------------------------------------------
    // II-A. ÇEMBER BAŞLANGICINA HAVA HAREKETİ ve Z-Drop
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "2. Cember baslangicina havadan hareket...");
    visual_tools.publishText(text_pose, "1/4 Cember Hazirlik", rvt::YELLOW, rvt::XLARGE);
    visual_tools.trigger();

    geometry_msgs::Pose circle_start_pose_lifted = center_pose_lifted;
    circle_start_pose_lifted.position.x = center_x + circle_radius;
    circle_start_pose_lifted.position.y = center_y;

    move_group.setPoseTarget(circle_start_pose_lifted);
    success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

    if (success) {
        move_group.execute(my_plan);
    } else {
        ROS_ERROR_NAMED("robot_kol", "Cember baslangicina havadan hareket BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    // Z'de çizim yüzeyine in
    if (!move_z_offset(move_group, -z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Cember Z-Drop BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    // -----------------------------------------------------------------------------------
    // III-A. ÇEMBER ÇİZİMİ
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "3. Cember cizme islemi baslatiliyor (3.2cm yaricap)...");
    visual_tools.publishText(text_pose, "1/4 Cember Ciziliyor", rvt::GREEN, rvt::XLARGE);
    visual_tools.trigger();

    geometry_msgs::Pose current_surface_pose = move_group.getCurrentPose().pose;
    std::vector<geometry_msgs::Pose> circle_waypoints;
    circle_waypoints.push_back(current_surface_pose); // Başlangıç noktası

    for (double angle = (2 * M_PI / 30.0); angle <= 2 * M_PI; angle += (2 * M_PI / 30.0))
    {
        geometry_msgs::Pose target_pose = current_surface_pose;
        target_pose.position.x = center_x + circle_radius * cos(angle);
        target_pose.position.y = center_y + circle_radius * sin(angle);
        target_pose.position.z = center_z_surface;
        target_pose.orientation = fixed_orientation;
        circle_waypoints.push_back(target_pose);
    }
    circle_waypoints.push_back(circle_waypoints[0]); // Çemberi kapat

    moveit_msgs::RobotTrajectory circle_trajectory;
    double circle_fraction = move_group.computeCartesianPath(
        circle_waypoints, eef_step, jump_threshold, circle_trajectory);

    ROS_INFO_NAMED("robot_kol", "Cember Kartesyen yol. Basari orani: %.1f%%", circle_fraction * 100.0);

    if (circle_fraction > 0.95)
    {
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(
            circle_trajectory, move_group, joint_model_group);
        visual_tools.publishPath(pose_path, rvt::GREEN, rvt::MEDIUM);
        visual_tools.trigger();

        my_plan.trajectory_ = circle_trajectory;
        move_group.execute(my_plan);
        ROS_INFO_NAMED("robot_kol", "Cember cizimi BASARILI.");
    }
    else
    {
        ROS_ERROR_NAMED("robot_kol", "Cember cizimi BASARISIZ! Planlama orani: %.1f%%", circle_fraction * 100.0);
    }
    ros::Duration(1.0).sleep();


    // ===============================================================================
    // KARE ÇİZİMİ (2. ŞEKİL)
    // ===============================================================================

    // -----------------------------------------------------------------------------------
    // IV-B. ÇİZİM ARASI GEÇİŞ (Z-Lift ve Hava Hareketi)
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "4. Kare cizimi icin hazirlik: Z-Lift ve gorsel temizlik...");

    if (!move_z_offset(move_group, z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Cember bitisi Z-Lift BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose, "2/4 Kareye Gecis (Havadan)", rvt::YELLOW, rvt::XLARGE);
    visual_tools.trigger();

    // Kare başlangıç noktasına hava hareketi (Sağ Alt Köşe, Z hala havada)
    geometry_msgs::Pose square_start_pose_lifted = move_group.getCurrentPose().pose;
    square_start_pose_lifted.position.x = center_x + square_half_side;
    square_start_pose_lifted.position.y = center_y - square_half_side;

    move_group.setPoseTarget(square_start_pose_lifted);
    success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
        move_group.execute(my_plan);
    } else {
        ROS_ERROR_NAMED("robot_kol", "Kare baslangicina havadan hareket BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    // Z'de çizim yüzeyine in
    if (!move_z_offset(move_group, -z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Kare Z-Drop BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }


    // -----------------------------------------------------------------------------------
    // V-B. KARE ÇİZİMİ
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "5. Kare cizme islemi baslatiliyor (4.4x4.4cm kenar)...");
    visual_tools.publishText(text_pose, "2/4 Kare Ciziliyor", rvt::BLUE, rvt::XLARGE);
    visual_tools.trigger();

    moveit_msgs::RobotTrajectory square_trajectory;
    std::vector<geometry_msgs::Pose> square_waypoints;

    geometry_msgs::Pose start_of_square = move_group.getCurrentPose().pose;
    square_waypoints.push_back(start_of_square); // Başlangıç noktası (Sağ Alt)

    // Köşeleri sırayla ekle: Sağ Üst, Sol Üst, Sol Alt, Sağ Alt

    // 1. Sağ Üst Köşe
    geometry_msgs::Pose corner1 = start_of_square;
    corner1.position.y = center_y + square_half_side;
    square_waypoints.push_back(corner1);

    // 2. Sol Üst Köşe
    geometry_msgs::Pose corner2 = start_of_square;
    corner2.position.x = center_x - square_half_side;
    corner2.position.y = center_y + square_half_side;
    square_waypoints.push_back(corner2);

    // 3. Sol Alt Köşe
    geometry_msgs::Pose corner3 = start_of_square;
    corner3.position.x = center_x - square_half_side;
    corner3.position.y = center_y - square_half_side;
    square_waypoints.push_back(corner3);

    // 4. Başlangıca Dön (Sağ Alt Köşe)
    square_waypoints.push_back(start_of_square);

    double square_fraction = move_group.computeCartesianPath(
        square_waypoints, eef_step, jump_threshold, square_trajectory);

    ROS_INFO_NAMED("robot_kol", "Kare Kartesyen yol. Basari orani: %.1f%%", square_fraction * 100.0);

    if (square_fraction > 0.95)
    {
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(
            square_trajectory, move_group, joint_model_group);

        visual_tools.publishPath(pose_path, rvt::BLUE, rvt::MEDIUM);
        visual_tools.trigger();
        ros::Duration(0.5).sleep();

        my_plan.trajectory_ = square_trajectory;
        move_group.execute(my_plan);
        ROS_INFO_NAMED("robot_kol", "Kare cizimi BASARILI.");
    }
    else
    {
        ROS_ERROR_NAMED("robot_kol", "Kare cizimi BASARISIZ! Planlama orani: %.1f%%", square_fraction * 100.0);
    }

    // ===============================================================================
    // ELİPS ÇİZİMİ (3. ŞEKİL)
    // ===============================================================================

    // -----------------------------------------------------------------------------------
    // VI-C. ÇİZİM ARASI GEÇİŞ (Z-Lift ve Hava Hareketi)
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "6. Elips cizimi icin hazirlik: Z-Lift ve gorsel temizlik...");

    if (!move_z_offset(move_group, z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Kare bitisi Z-Lift BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose, "3/4 Elipse Gecis (Havadan)", rvt::YELLOW, rvt::XLARGE);
    visual_tools.trigger();

    // Elips başlangıç noktasına hava hareketi (Sağ uç nokta, Z hala havada)
    geometry_msgs::Pose ellipse_start_pose_lifted = move_group.getCurrentPose().pose;
    ellipse_start_pose_lifted.position.x = center_x + ellipse_a;
    ellipse_start_pose_lifted.position.y = center_y;

    move_group.setPoseTarget(ellipse_start_pose_lifted);
    success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
        move_group.execute(my_plan);
    } else {
        ROS_ERROR_NAMED("robot_kol", "Elips baslangicina havadan hareket BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    // Z'de çizim yüzeyine in
    if (!move_z_offset(move_group, -z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Elips Z-Drop BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }


    // -----------------------------------------------------------------------------------
    // VII-C. ELİPS ÇİZİMİ
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "7. Elips cizme islemi baslatiliyor (3.5x2.5cm eksenler)...");
    visual_tools.publishText(text_pose, "3/4 Elips Ciziliyor", rvt::RED, rvt::XLARGE);
    visual_tools.trigger();

    moveit_msgs::RobotTrajectory ellipse_trajectory;
    std::vector<geometry_msgs::Pose> ellipse_waypoints;

    geometry_msgs::Pose start_of_ellipse = move_group.getCurrentPose().pose;
    ellipse_waypoints.push_back(start_of_ellipse);

    // Elips yol noktalarını hesapla
    const int num_ellipse_points = 50;
    for (int i = 1; i <= num_ellipse_points; ++i)
    {
        double angle = (double)i / (double)num_ellipse_points * (2 * M_PI);
        geometry_msgs::Pose target_pose = start_of_ellipse;
        target_pose.position.x = center_x + ellipse_a * cos(angle);
        target_pose.position.y = center_y + ellipse_b * sin(angle);
        target_pose.position.z = center_z_surface;
        target_pose.orientation = fixed_orientation;
        ellipse_waypoints.push_back(target_pose);
    }

    double ellipse_fraction = move_group.computeCartesianPath(
        ellipse_waypoints, eef_step, jump_threshold, ellipse_trajectory);

    ROS_INFO_NAMED("robot_kol", "Elips Kartesyen yol. Basari orani: %.1f%%", ellipse_fraction * 100.0);

    if (ellipse_fraction > 0.95)
    {
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(
            ellipse_trajectory, move_group, joint_model_group);

        visual_tools.publishPath(pose_path, rvt::RED, rvt::MEDIUM);
        visual_tools.trigger();
        ros::Duration(0.5).sleep();

        my_plan.trajectory_ = ellipse_trajectory;
        move_group.execute(my_plan);

        ROS_INFO_NAMED("robot_kol", "Elips cizimi BASARILI.");
    }
    else
    {
        ROS_ERROR_NAMED("robot_kol", "Elips cizimi BASARISIZ! Planlama orani: %.1f%%", ellipse_fraction * 100.0);
    }

    // ===============================================================================
    // SONSUZLUK İŞARETİ / FIGURE-8 (4. ŞEKİL)
    // ===============================================================================

    // -----------------------------------------------------------------------------------
    // VIII-D. ÇİZİM ARASI GEÇİŞ (Z-Lift ve Hava Hareketi - Merkeze Git)
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "8. Sonsuzluk cizimi icin hazirlik: Z-Lift ve (0,0) merkeze hareket...");

    if (!move_z_offset(move_group, z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Elips bitisi Z-Lift BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose, "4/4 Sonsuzluk Işareti Gecis (Havadan)", rvt::YELLOW, rvt::XLARGE);
    visual_tools.trigger();

    // Sonsuzluk başlangıç noktasına hava hareketi (t=0 -> X=0, Y=0. Yani merkeze dön)
    geometry_msgs::Pose infinity_start_pose_lifted = move_group.getCurrentPose().pose;
    infinity_start_pose_lifted.position.x = center_x; // Tam merkeze
    infinity_start_pose_lifted.position.y = center_y; // Tam merkeze

    move_group.setPoseTarget(infinity_start_pose_lifted);
    success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (success) {
        move_group.execute(my_plan);
    } else {
        ROS_ERROR_NAMED("robot_kol", "Sonsuzluk baslangicina havadan hareket (Merkeze) BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }

    // Z'de çizim yüzeyine in
    if (!move_z_offset(move_group, -z_lift)) {
        ROS_ERROR_NAMED("robot_kol", "Sonsuzluk Z-Drop BASARISIZ! Uygulama sonlandiriliyor.");
        ros::shutdown();
        return 1;
    }


    // -----------------------------------------------------------------------------------
    // IX-D. SONSUZLUK İŞARETİ ÇİZİMİ (YENİ FORMÜL VE AZALTILMIŞ ÇÖZÜNÜRLÜK)
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "9. Sonsuzluk (Figure-8) cizme islemi baslatiliyor (Yeni Lemniskat Formulu ve Azaltilmis Cozunurluk)...");
    visual_tools.publishText(text_pose, "4/4 Sonsuzluk Ciziliyor", rvt::PURPLE, rvt::XLARGE);
    visual_tools.trigger();

    moveit_msgs::RobotTrajectory infinity_trajectory;
    std::vector<geometry_msgs::Pose> infinity_waypoints;

    geometry_msgs::Pose start_of_infinity = move_group.getCurrentPose().pose;
    infinity_waypoints.push_back(start_of_infinity); // Tam merkez (t=0)

    // *** DÜZELTME: Ara nokta sayısı 400'den 200'e düşürüldü. ***
    const int num_infinity_points = 200;
    for (int i = 1; i <= num_infinity_points; ++i)
    {
        double t = (double)i / (double)num_infinity_points * (2 * M_PI);
        geometry_msgs::Pose target_pose = start_of_infinity;

        // Lemniskat Formülü: x(t) = A*sin(t), y(t) = B*sin(t)cos(t)
        target_pose.position.x = center_x + infinity_a * sin(t);
        target_pose.position.y = center_y + infinity_b * sin(t) * cos(t);

        target_pose.position.z = center_z_surface;
        target_pose.orientation = fixed_orientation;
        infinity_waypoints.push_back(target_pose);
    }

    double infinity_fraction = move_group.computeCartesianPath(
        infinity_waypoints, eef_step, jump_threshold, infinity_trajectory);

    ROS_INFO_NAMED("robot_kol", "Sonsuzluk Kartesyen yol. Basari orani: %.1f%%", infinity_fraction * 100.0);

    if (infinity_fraction > 0.95)
    {
        std::vector<geometry_msgs::Pose> pose_path = convertJointPathToPosePath(
            infinity_trajectory, move_group, joint_model_group);

        visual_tools.publishPath(pose_path, rvt::PURPLE, rvt::MEDIUM);
        visual_tools.trigger();
        ros::Duration(0.5).sleep();

        my_plan.trajectory_ = infinity_trajectory;
        move_group.execute(my_plan);

        ROS_INFO_NAMED("robot_kol", "Sonsuzluk cizimi BASARILI.");
    }
    else
    {
        ROS_ERROR_NAMED("robot_kol", "Sonsuzluk cizimi BASARISIZ! Planlama orani: %.1f%%", infinity_fraction * 100.0);
    }


    // -----------------------------------------------------------------------------------
    // X. GÜVENLİ BAŞLANGIÇ POZUNA GERİ DÖN (Temizlik)
    // -----------------------------------------------------------------------------------
    ROS_INFO_NAMED("robot_kol", "10. Guvenli baslangic pozisyonuna geri donuluyor ve uygulama kapaniyor...");

    // Z-Lift ile çizimden ayrıl
    if (!move_z_offset(move_group, z_lift)) {
        ROS_WARN_NAMED("robot_kol", "Son Z-Lift BASARISIZ oldu ancak devam ediliyor.");
    }

    visual_tools.deleteAllMarkers();
    visual_tools.publishText(text_pose, "Islem Tamamlandi", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    // Robotu ilk başlangıç pozisyonuna döndür
    move_group.setJointValueTarget(safe_start_joint_positions);
    success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

    if (success)
    {
        move_group.execute(my_plan);
        ROS_INFO_NAMED("robot_kol", "Geri donus BASARILI. Uygulama kapaniyor.");
    }
    else
    {
        ROS_WARN_NAMED("robot_kol", "Geri donus BASARISIZ oldu ancak uygulama kapaniyor.");
    }

    ros::Duration(3.0).sleep();
    ros::shutdown();
    return 0;
}

