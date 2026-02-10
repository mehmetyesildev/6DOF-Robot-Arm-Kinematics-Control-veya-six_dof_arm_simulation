#include <iostream>
#include <ros/ros.h>
#include <cmath>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <Eigen/Dense>

#include <sensor_msgs/JointState.h> // JointState mesaj tipini kullanmak için

using namespace KDL;
using namespace Eigen;
using namespace std;

// SINUS SINYALI PARAMETRELERI
const double AMPLITUDE = 0.05; // Z yonunde 5 cm genlik
const double FREQUENCY = 0.5; // 0.5 Hz (2 saniyede bir periyot)
const double RATE_HZ = 100.0; // Kontrol dongusu hizi (100 Hz)

Eigen::MatrixXd sozde_ters_hesapla(const KDL::Jacobian& J)
{
    // 1. KDL::Jacobian'i Eigen::MatrixXd'ye donusturme (6xN, N=mafsal_sayisi)
    MatrixXd J_eigen(J.data.rows(), J.data.cols());
    for (int i = 0; i < J.data.rows(); ++i) {
        for (int j = 0; j < J.data.cols(); ++j) {
            J_eigen(i, j) = J(i, j);
        }
    }

    // 2. Tekil Deger Ayrışımı (SVD) hesaplama
    // SVD: J = U * S * V^T
    JacobiSVD<MatrixXd> svd(J_eigen, ComputeFullU | ComputeFullV);

    // U (6x6), V (NxN) matrislerini ve tekil degerleri (Singular Values) al
    MatrixXd U = svd.matrixU();
    MatrixXd V = svd.matrixV();
    VectorXd S = svd.singularValues();

    // 3. Tekil Degerlerin Tersini (S+) hesapla
    double epsilon = 1e-6; // Tekillik (Singularity) toleransi
    VectorXd S_inv = VectorXd::Zero(S.size());
    for (int i = 0; i < S.size(); ++i) {
        if (S(i) > epsilon) {
            S_inv(i) = 1.0 / S(i);
        }
    }

    // 4. Sözde Ters Matrisi (J+) Olustur: J+ = V * Sigma+ * U^T
    // Sigma_inv matrisi (N x 6) olmali
    MatrixXd Sigma_inv = MatrixXd::Zero(V.cols(), U.rows()); // V.cols() = N (mafsal_sayisi), U.rows() = 6
    for (int i = 0; i < S_inv.size(); ++i) {
        Sigma_inv(i, i) = S_inv(i);
    }

    // Pseudo-Inverse hesaplamasi: (NxN) * (Nx6) * (6x6) = Nx6
    return V * Sigma_inv * U.transpose();
}


KDL::Chain robot_zinciri_olustur()
{
    KDL::Chain zincir;

    // Pedestal'dan base_link'e Z offseti.
    // URDF'deki base_pedestal_joint'in origin z değeri: 0.2 metre.
    // JKL1'in origin'i base_link'e göre verildiği için bu ofseti eklemeliyiz.
    const double BASE_Z_OFFSET = 0.2;

    // KDL::Joint constructor'i: Joint(const Vector& _origin, const Vector& _axis, const JointType& type)
    // _origin: Joint'in kendi lokal koordinat sistemindeki (parent link'e göre değil!) konumu. Genellikle (0,0,0).
    // _axis: Joint'in dönüş ekseni.

    // --- SEGMENT 1: base_link -> JKL1 -> LKL1 ---
    // JKL1 Joint Tanımı: axis xyz="0 -0.950178193313767 -0.311707235961865"
    KDL::Joint joint1(KDL::Vector::Zero(), KDL::Vector(0, -0.950178193313767, -0.311707235961865), KDL::Joint::RotAxis);
    // JKL1 Origin (parent link'ten bu joint'e olan Frame): xyz="-0.119911595296941 0 1.2673449974201" rpy="0 0 1.5707963267949"
    KDL::Rotation rot1 = KDL::Rotation::RPY(0.0, 0.0, 1.5707963267949);
    KDL::Vector pos1(-0.119911595296941, 0.0, 1.2673449974201 + BASE_Z_OFFSET);
    zincir.addSegment(Segment(joint1, Frame(rot1, pos1)));

    // --- SEGMENT 2: LKL1 -> JKL2 -> LKL2 ---
    // JKL2 Joint Tanımı: axis xyz="-1 0 0"
    KDL::Joint joint2(KDL::Vector::Zero(), KDL::Vector(-1.0, 0.0, 0.0), KDL::Joint::RotAxis);
    // JKL2 Origin (parent link'ten bu joint'e olan Frame): xyz="-0.0300007513110643 0.0481697030691494 0.0312158251163472" rpy="0 0 0"
    KDL::Rotation rot2 = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    KDL::Vector pos2(-0.0300007513110643, 0.0481697030691494, 0.0312158251163472);
    zincir.addSegment(Segment(joint2, Frame(rot2, pos2)));

    // --- SEGMENT 3: LKL2 -> JKL3 -> LKL3 ---
    // JKL3 Joint Tanımı: axis xyz="0 0.950178193313769 0.311707235961858"
    KDL::Joint joint3(KDL::Vector::Zero(), KDL::Vector(0.0, 0.950178193313769, 0.311707235961858), KDL::Joint::RotAxis);
    // JKL3 Origin (parent link'ten bu joint'e olan Frame): xyz="0.031249999999998 0.169784227080098 0.040963865943201" rpy="0 0 0"
    KDL::Rotation rot3 = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    KDL::Vector pos3(0.031249999999998, 0.169784227080098, 0.040963865943201);
    zincir.addSegment(Segment(joint3, Frame(rot3, pos3)));

    // --- SEGMENT 4: LKL3 -> JKL4 -> LKL4 ---
    // JKL4 Joint Tanımı: axis xyz="1 0 0"
    KDL::Joint joint4(KDL::Vector::Zero(), KDL::Vector(1.0, 0.0, 0.0), KDL::Joint::RotAxis);
    // JKL4 Origin (parent link'ten bu joint'e olan Frame): xyz="-0.0334999999999988 0.0481697030691741 0.0312158251163501" rpy="0 0 0"
    KDL::Rotation rot4 = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    KDL::Vector pos4(-0.0334999999999988, 0.0481697030691741, 0.0312158251163501);
    zincir.addSegment(Segment(joint4, Frame(rot4, pos4)));

    // --- SEGMENT 5: LKL4 -> JKL5 -> LKL5 ---
    // JKL5 Joint Tanımı: axis xyz="0 0.95018 0.31171"
    KDL::Joint joint5(KDL::Vector::Zero(), KDL::Vector(0.0, 0.95018, 0.31171), KDL::Joint::RotAxis);
    // JKL5 Origin (parent link'ten bu joint'e olan Frame): xyz="0.03075 0.14175 0.031769" rpy="0 0 0"
    KDL::Rotation rot5 = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    KDL::Vector pos5(0.03075, 0.14175, 0.031769);
    zincir.addSegment(Segment(joint5, Frame(rot5, pos5)));

    // --- END-EFFECTOR Segmenti: LKL5 -> JKL5_dummy_joint -> LKL5_dummy (Uç Efektör) ---
    // JKL5_dummy_joint origin: xyz="0 0.02 0" rpy="0 0 0"
    // Bu, LKL5'ten son "gerçek" uç efektör noktasına olan sabit bir dönüşümdür.
    // Son segment genellikle hareketli bir joint içermez, sadece son linkten
    // uç efektör noktasına olan sabit dönüşümü gösterir.
    // Joint() ifadesi burada sabit bir bağlantıyı temsil eder (fixed joint).
    KDL::Frame uc_efektor_cercevesi(KDL::Rotation::RPY(0.0, 0.0, 0.0), KDL::Vector(0.0, 0.02, 0.0));
    zincir.addSegment(Segment(Joint(), uc_efektor_cercevesi));

    return zincir;
}

// Ana fonksiyon
int main(int argc, char** argv)
{
    ros::init(argc, argv, "soru6_node");
    ros::NodeHandle nh;

    ROS_INFO("KDL Ters Diferansiyel Kinematik (Soru 6) Dugumu Baslatildi.");

    // JointState mesajlarini yayinlamak icin Publisher
    ros::Publisher joint_state_pub = nh.advertise<sensor_msgs::JointState>("/joint_states", 1);
    // JointState mesaj nesnesi
    sensor_msgs::JointState joint_state_msg;
    // Mafsal isimlerini tanimla (URDF'deki joint name'ler ile EŞLEŞMELİ!)
    joint_state_msg.name.push_back("JKL1");
    joint_state_msg.name.push_back("JKL2");
    joint_state_msg.name.push_back("JKL3");
    joint_state_msg.name.push_back("JKL4");
    joint_state_msg.name.push_back("JKL5");
    // Pozisyon dizisinin boyutunu ayarla
    joint_state_msg.position.resize(5);


    KDL::Chain robot_zinciri = robot_zinciri_olustur();
    unsigned int mafsal_sayisi = robot_zinciri.getNrOfJoints();

    // 5 mafsali dogrulama (JKL1'den JKL5'e)
    if (mafsal_sayisi != 5) {
        ROS_ERROR("URDF'den 5 yerine %d mafsal algilandi. Lutfen zincir tanimini kontrol edin. Program sonlandiriliyor.", mafsal_sayisi);
        return -1;
    }

    ChainFkSolverPos_recursive fk_solver(robot_zinciri);
    ChainJntToJacSolver j_solver(robot_zinciri);
    KDL::Jacobian J_matris(mafsal_sayisi);

    KDL::JntArray mevcut_acilar(mafsal_sayisi);
    KDL::Frame mevcut_pozisyon;

    // Baslangic acilari (Tum acilar 0.0 radyan)
    for (unsigned int i = 0; i < mafsal_sayisi; ++i) {
        mevcut_acilar(i) = 0.0;
    }

    // Baslangic ileri kinematiği (FK) hesapla
    if (fk_solver.JntToCart(mevcut_acilar, mevcut_pozisyon) < 0) {
        ROS_ERROR("Baslangic pozisyonu FK ile hesaplanirken kritik hata olustu. Program sonlandiriliyor.");
        return -1;
    }

    double z_merkez = mevcut_pozisyon.p.z();
    ROS_INFO("URDF tabanli KDL zinciri kuruldu. Baslangic Z: %.4f metre. Genlik: %.3f metre.", z_merkez, AMPLITUDE);

    ros::Rate rate(RATE_HZ);
    double initial_time = ros::Time::now().toSec();
    double dt = 1.0 / RATE_HZ;

    while (ros::ok())
    {
        double current_time = ros::Time::now().toSec();
        double elapsed_time = current_time - initial_time;
        double angular_freq = 2 * M_PI * FREQUENCY;

        // --- 1. HEDEF Z HIZINI HESAPLAMA ---
        // Z pozisyonu: z_merkez + AMPLITUDE * sin(angular_freq * elapsed_time)
        // Z hizi (türev): AMPLITUDE * angular_freq * cos(angular_freq * elapsed_time)
        double z_velocity_hedef = AMPLITUDE * angular_freq * cos(angular_freq * elapsed_time);
        KDL::Twist hedef_twist(KDL::Vector(0.0, 0.0, z_velocity_hedef), KDL::Vector::Zero());

        // --- 2. TERS DIFERANSIYEL KINEMATIK (IDK) COZUMU ---
        // Mevcut acilar icin Jacobi matrisini hesapla
        j_solver.JntToJac(mevcut_acilar, J_matris);
        // Jacobi matrisinin sozde tersini hesapla
        Eigen::MatrixXd J_sozde_ters = sozde_ters_hesapla(J_matris);

        // Hedef Twist'i Eigen vektörüne dönüştür
        Eigen::VectorXd hedef_twist_eigen(6);
        hedef_twist_eigen << hedef_twist.vel.x(), hedef_twist.vel.y(), hedef_twist.vel.z(),
                             hedef_twist.rot.x(), hedef_twist.rot.y(), hedef_twist.rot.z();

        // Mafsal hizlarini hesapla: q_dot = J+ * X_dot (X_dot = hedef_twist_eigen)
        Eigen::VectorXd q_dot_eigen = J_sozde_ters * hedef_twist_eigen;

        // Mafsal acilarini guncelle: q(t+dt) = q(t) + q_dot * dt
        for (unsigned int i = 0; i < mafsal_sayisi; ++i)
        {
            mevcut_acilar(i) += q_dot_eigen(i) * dt;
        }

        // --- 3. SONUCU KONTROL ETME VE LOGLAMA ---
        // Yeni acilarla ileri kinematiği tekrar hesapla
        fk_solver.JntToCart(mevcut_acilar, mevcut_pozisyon);
        double z_gercek = mevcut_pozisyon.p.z();
        double z_target_pos = z_merkez + AMPLITUDE * sin(angular_freq * elapsed_time);

        ROS_INFO("Zaman: %.2f s | Hedef Z: %.4f m | Gercek Z: %.4f m | Q1: %.2f deg | Q2: %.2f deg | Q3: %.2f deg | Q4: %.2f deg | Q5: %.2f deg",
                 elapsed_time, z_target_pos, z_gercek,
                 mevcut_acilar(0) * 180.0 / M_PI,
                 mevcut_acilar(1) * 180.0 / M_PI,
                 mevcut_acilar(2) * 180.0 / M_PI,
                 mevcut_acilar(3) * 180.0 / M_PI,
                 mevcut_acilar(4) * 180.0 / M_PI
                 );

        // JointState mesajini doldur ve yayinla!
        joint_state_msg.header.stamp = ros::Time::now(); // Mesajın zaman damgasını ayarla
        for (unsigned int i = 0; i < mafsal_sayisi; ++i)
        {
            joint_state_msg.position[i] = mevcut_acilar(i); // Mafsal açılarını (radyan cinsinden) doldur
        }
        joint_state_pub.publish(joint_state_msg); // Mesajı yayınla

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
