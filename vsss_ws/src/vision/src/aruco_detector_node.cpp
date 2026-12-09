#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <cmath>
#include <map>
#include <vector>
#include <cstdlib>

class ArucoDetectorNode : public rclcpp::Node {
public:
    ArucoDetectorNode() : Node("aruco_detector") {\
        std::string default_path = std::string(std::getenv("HOME")) +
                                "/C-ROS-LARC-VSSS/vsss_ws/src/vision/config/homography.yaml";
        this->declare_parameter<std::string>("homography_file", default_path);
        homography_path_ = this->get_parameter("homography_file").as_string();
        cv::FileStorage fs(homography_path_, cv::FileStorage::READ);
        if (fs.isOpened()) {
            fs["H"] >> H_;
            fs.release();
            if (H_.rows == 3 && H_.cols == 3) {
                has_homography_ = true;
                RCLCPP_INFO(this->get_logger(), "Homografia cargada desde %s", homography_path_.c_str());
            }
        }

        // 2. Configurar diccionario ArUco Original (Reglamento LARC VSSS)
        dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL);
        parameters_ = cv::aruco::DetectorParameters::create();

        parameters_->adaptiveThreshWinSizeMin = 5;
        parameters_->adaptiveThreshWinSizeMax = 25;
        parameters_->adaptiveThreshWinSizeStep = 4;
        parameters_->adaptiveThreshConstant = 5;

        // Filtrar por tamaño: ignora cruces pequeñas y rectángulos grandes como la portería
        parameters_->minMarkerPerimeterRate = 0.015;
        parameters_->maxMarkerPerimeterRate = 0.12;

        // Mejorar la decodificación de los bits internos
        parameters_->perspectiveRemovePixelPerCell = 8;           // Más resolución al leer cada bit (default es 4)
        parameters_->perspectiveRemoveIgnoredMarginPerCell = 0.25;// Ignora los bordes borrosos de cada celda
        parameters_->maxErroneousBitsInBorderRate = 0.35;         // Evita falsos positivos como id=0
        parameters_->errorCorrectionRate = 0.8;                   // Mayor tolerancia a 1 bit borroso
        parameters_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_NONE; // Evita desalinear la cuadrícula

        // 3. Suscripciones
        rclcpp::SensorDataQoS qos_sensor;
        sub_camera_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/vsss/image", qos_sensor,
            std::bind(&ArucoDetectorNode::image_callback, this, std::placeholders::_1));

        rclcpp::QoS qos_transient(1);
        qos_transient.transient_local();
        sub_homography_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/vision/homography_matrix", qos_transient,
            std::bind(&ArucoDetectorNode::homography_callback, this, std::placeholders::_1));

        // 4. Publicadores por cada ID oficial (Azul: 256, 272, 273 | Amarillo: 955, 771, 939)
        const std::vector<int> valid_ids = {256, 272, 273, 955, 771, 939};
        for (int id : valid_ids) {
            std::string topic = "/vision/robot_" + std::to_string(id);
            pub_robots_[id] = this->create_publisher<geometry_msgs::msg::Pose2D>(topic, 10);
        }

        pub_debug_ = this->create_publisher<sensor_msgs::msg::Image>("/vision/aruco_debug", 10);
        RCLCPP_INFO(this->get_logger(), "ArucoDetectorNode iniciado. Esperando /vsss/image...");
    }

private:
    std::string homography_path_;
    void homography_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() != 9) return;
        H_ = cv::Mat(3, 3, CV_64F);
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                H_.at<double>(r, c) = msg->data[r * 3 + c];
            }
        }
        has_homography_ = true;
        RCLCPP_INFO(this->get_logger(), "Homografia actualizada desde topico.");
    }

    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        try {
            cv::Mat frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
            cv::Mat red_channel;
            cv::extractChannel(frame, red_channel, 2);

            const float scale = 2.0f;
            cv::Mat upscaled;
            cv::resize(red_channel, upscaled, cv::Size(), scale, scale, cv::INTER_LINEAR);

            std::vector<int> ids;
            std::vector<std::vector<cv::Point2f>> corners, rejected;
            cv::aruco::detectMarkers(upscaled, dictionary_, corners, ids, parameters_, rejected);

            // Regresar esquinas detectadas y rechazadas a la escala original
            for (auto& mc : corners) {
                for (auto& pt : mc) { pt.x /= scale; pt.y /= scale; }
            }
            for (auto& rc : rejected) {
                for (auto& pt : rc) { pt.x /= scale; pt.y /= scale; }
            }

            // Diagnóstico: dibuja en rojo los cuadrados encontrados pero no decodificados
            cv::aruco::drawDetectedMarkers(frame, rejected, cv::noArray(), cv::Scalar(0, 0, 255));

            if (!ids.empty()) {
                cv::aruco::drawDetectedMarkers(frame, corners, ids);

                for (size_t i = 0; i < ids.size(); ++i) {
                    int id = ids[i];
                    if (pub_robots_.find(id) == pub_robots_.end()) continue;

                    // Centro y dirección en píxeles para dibujar flecha en debug
                    cv::Point2f c_px = (corners[i][0] + corners[i][1] + corners[i][2] + corners[i][3]) * 0.25f;
                    cv::Point2f top_px = (corners[i][0] + corners[i][1]) * 0.5f;
                    cv::arrowedLine(frame, c_px, top_px, cv::Scalar(0, 255, 0), 2);

                    if (!has_homography_) continue;

                    // Transformar las 4 esquinas a coordenadas reales (metros)
                    std::vector<cv::Point2f> world_corners(4);
                    cv::perspectiveTransform(corners[i], world_corners, H_);

                    cv::Point2f center_w = (world_corners[0] + world_corners[1] +
                                            world_corners[2] + world_corners[3]) * 0.25f;
                    cv::Point2f top_w = (world_corners[0] + world_corners[1]) * 0.5f;
                    cv::Point2f bot_w = (world_corners[2] + world_corners[3]) * 0.5f;

                    double theta = std::atan2(top_w.y - bot_w.y, top_w.x - bot_w.x);

                    geometry_msgs::msg::Pose2D pose_msg;
                    pose_msg.x = center_w.x;
                    pose_msg.y = center_w.y;
                    pose_msg.theta = theta;
                    pub_robots_[id]->publish(pose_msg);
                }
            }

            auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", frame).toImageMsg();
            pub_debug_->publish(*debug_msg);

        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Error cv_bridge: %s", e.what());
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_camera_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_homography_;
    std::map<int, rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr> pub_robots_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_;

    cv::Ptr<cv::aruco::Dictionary> dictionary_;
    cv::Ptr<cv::aruco::DetectorParameters> parameters_;
    cv::Mat H_;
    bool has_homography_ = false;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArucoDetectorNode>());
    rclcpp::shutdown();
    return 0;
}