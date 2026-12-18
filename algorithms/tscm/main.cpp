#include "findCorner.h"
#include <opencv2/opencv.hpp>
#include "TS.h"
#include "multi_calib.h"
#include "cout_style.h"
#include "calibration_options.hpp"
#include "calibration_transform.hpp"
#include "monocular_calibration.hpp"
#include "calibration_solver.hpp"
#include <time.h>
#include <chrono>
#include <filesystem>
#include <mutex>
#include <future>
#include <fstream>
#include <memory>
#include <thread>

#if defined(TSCM_HAVE_GUI)
#include <QApplication>
#include <QEventLoop>
#include <QGridLayout>
#include <QImage>
#include <QKeyEvent>
#include <QLabel>
#include <QPixmap>
#include <QVBoxLayout>
#include <QWidget>
#endif

// 全局变量，用于存储四个相机的图像
cv::Mat front_img, right_img, rear_img, left_img;
std::mutex img_mutex;

#if defined(TSCM_HAVE_GUI)
QImage Mat2QImage(const cv::Mat &mat)
{
    switch (mat.type())
    {
    case CV_8UC1:
    {
        QImage img((const unsigned char *)mat.data, mat.cols, mat.rows, mat.step, QImage::Format_Grayscale8);
        return img;
    }
    case CV_8UC3:
    {
        QImage img((const unsigned char *)mat.data, mat.cols, mat.rows, mat.step, QImage::Format_RGB888);
        return img.rgbSwapped();
    }
    case CV_8UC4:
    {
        QImage img((const unsigned char *)mat.data, mat.cols, mat.rows, mat.step, QImage::Format_ARGB32);
        return img;
    }
    default:
    {
        return QImage();
    }
    }
}
#endif


#if defined(TSCM_HAVE_GUI)
class CalibrationDisplayWidget : public QWidget
{
public:
    explicit CalibrationDisplayWidget(QWidget *parent = nullptr)
        : QWidget(parent)
    {
        setFocusPolicy(Qt::StrongFocus);
    }

protected:
    void keyPressEvent(QKeyEvent *event) override
    {
        if (event->key() == Qt::Key_Escape)
        {
            close();
            event->accept();
            return;
        }
        QWidget::keyPressEvent(event);
    }
};

class CalibrationDisplay
{
public:
    CalibrationDisplay()
    {
        // QApplication and all Widgets are constructed and used by main thread.
        window_.setWindowTitle("TSCM calibration");

        // 创建一个2x2的网格布局
        QGridLayout *layout = new QGridLayout;

        // 创建用于显示图像的标签和描述标签的布局
        QLabel *front_label = new QLabel;
        QLabel *right_label = new QLabel;
        QLabel *rear_label = new QLabel;
        QLabel *left_label = new QLabel;
        front_label_ = front_label;
        right_label_ = right_label;
        rear_label_ = rear_label;
        left_label_ = left_label;

        // 使标签大小自适应图像
        front_label->setScaledContents(true);
        right_label->setScaledContents(true);
        rear_label->setScaledContents(true);
        left_label->setScaledContents(true);

        // 创建用于显示文字描述的标签
        QLabel *front_text = new QLabel("Front");
        QLabel *right_text = new QLabel("Right");
        QLabel *rear_text = new QLabel("Rear");
        QLabel *left_text = new QLabel("Left");

        // 设置文本居中
        front_text->setAlignment(Qt::AlignCenter);
        right_text->setAlignment(Qt::AlignCenter);
        rear_text->setAlignment(Qt::AlignCenter);
        left_text->setAlignment(Qt::AlignCenter);

        // 为每个图像和标签创建一个垂直布局
        QVBoxLayout *front_layout = new QVBoxLayout;
        QVBoxLayout *right_layout = new QVBoxLayout;
        QVBoxLayout *rear_layout = new QVBoxLayout;
        QVBoxLayout *left_layout = new QVBoxLayout;

        // 将图像和文字添加到各自的布局中
        front_layout->addWidget(front_label);
        front_layout->addWidget(front_text);

        right_layout->addWidget(right_label);
        right_layout->addWidget(right_text);

        rear_layout->addWidget(rear_label);
        rear_layout->addWidget(rear_text);

        left_layout->addWidget(left_label);
        left_layout->addWidget(left_text);

        // 将每个垂直布局添加到网格布局中
        layout->addLayout(front_layout, 0, 0);
        layout->addLayout(right_layout, 0, 1);
        layout->addLayout(rear_layout, 1, 1);
        layout->addLayout(left_layout, 1, 0);

        // 设置窗口的布局
        window_.setLayout(layout);
        window_.resize(1280, 960);
        window_.show();
        window_.activateWindow();
        window_.setFocus();
    }

    void update()
    {
        if (!window_.isVisible())
            return;

        {
            std::lock_guard<std::mutex> lock(img_mutex);

            if (!front_img.empty())
            {
                QImage front_qimg = Mat2QImage(front_img);
                front_label_->setPixmap(QPixmap::fromImage(front_qimg));
            }

            if (!right_img.empty())
            {
                QImage right_qimg = Mat2QImage(right_img);
                right_label_->setPixmap(QPixmap::fromImage(right_qimg));
            }

            if (!rear_img.empty())
            {
                QImage rear_qimg = Mat2QImage(rear_img);
                rear_label_->setPixmap(QPixmap::fromImage(rear_qimg));
            }

            if (!left_img.empty())
            {
                QImage left_qimg = Mat2QImage(left_img);
                left_label_->setPixmap(QPixmap::fromImage(left_qimg));
            }
        }
    }

    void close()
    {
        window_.close();
    }

private:
    CalibrationDisplayWidget window_;
    QLabel *front_label_ = nullptr;
    QLabel *right_label_ = nullptr;
    QLabel *rear_label_ = nullptr;
    QLabel *left_label_ = nullptr;
};
#endif

int CalibrationMain(int argc, char **argv)
{
    std::vector<std::string> arguments;
    arguments.reserve(static_cast<std::size_t>(argc));
    for (int index = 0; index < argc; ++index)
        arguments.emplace_back(argv[index]);

    CalibrationOptions options;
    std::string option_error;
    if (!ParseCalibrationOptions(arguments, &options, &option_error))
    {
        if (option_error != "help_requested")
            std::cerr << "Invalid arguments: " << option_error << std::endl;
        std::cerr << CalibrationUsage() << std::endl;
        return option_error == "help_requested" ? 0 : 2;
    }

    if (options.headless) {
        const auto result = tscm::Calibrate(options);
        const auto yaml = tscm::CalibrationYaml(result);
        const auto json = tscm::CalibrationReport(result);
        for (const auto& path : {options.output_path, options.report_path})
            if (!path.parent_path().empty())
                std::filesystem::create_directories(path.parent_path());
        std::ofstream yaml_file(options.output_path), json_file(options.report_path);
        yaml_file.exceptions(std::ios::failbit | std::ios::badbit);
        json_file.exceptions(std::ios::failbit | std::ios::badbit);
        yaml_file << yaml;
        json_file << json;
        yaml_file.close();
        json_file.close();
        std::cout << "Calibration complete: " << options.output_path << std::endl;
        return 0;
    }

    std::vector<SynchronizedImageSet> image_sets;
    if (!DiscoverSynchronizedImageSets(options, &image_sets, &option_error))
    {
        std::cerr << "Cannot discover synchronized images: " << option_error << std::endl;
        return 3;
    }

    std::array<std::vector<std::string>, 4> filenames;
    for (const auto &image_set : image_sets)
    {
        for (std::size_t role_index = 0; role_index < filenames.size(); ++role_index)
        {
            cv::Mat probe = cv::imread(image_set.paths[role_index].string(), cv::IMREAD_GRAYSCALE);
            if (probe.empty())
            {
                std::cerr << "Unreadable calibration image: " << image_set.paths[role_index] << std::endl;
                return 4;
            }
            filenames[role_index].push_back(image_set.paths[role_index].string());
        }
    }
    std::filesystem::create_directories(options.output_path.parent_path());
    std::filesystem::create_directories(options.report_path.parent_path());

#if defined(TSCM_HAVE_GUI)
    std::unique_ptr<QApplication> app;
    std::unique_ptr<CalibrationDisplay> display;
    if (!options.headless)
    {
        app = std::make_unique<QApplication>(argc, argv);
        display = std::make_unique<CalibrationDisplay>();
        app->processEvents();
    }
#else
    if (!options.headless)
    {
        std::cerr << "GUI support was not built; use --headless" << std::endl;
        return 2;
    }
#endif

    const double chessboard_size = options.square_size_mm;
    const cv::Size chessboard_num(options.target_columns, options.target_rows);

    // 定义四个相机对象
    TripleSphereCamera camera_1, camera_2, camera_3, camera_4;

    // 使用lambda表达式定义线程函数
    auto thread_func = [&](std::vector<std::string> filenames, double chessboard_size, cv::Size chessboard_num, TripleSphereCamera &camera, std::string window_name)
    {
        const CalibrationPreview preview = [&](const std::string& role, const cv::Mat& img) {
            std::lock_guard<std::mutex> lock(img_mutex);
            if (role == "front") front_img = img.clone();
            else if (role == "right") right_img = img.clone();
            else if (role == "rear") rear_img = img.clone();
            else if (role == "left") left_img = img.clone();
        };
        std::vector<cv::Point3d> world_coordinates = monocular_calib(filenames, chessboard_size, chessboard_num, camera, window_name, preview);
        return world_coordinates;
    };

    // 创建四个异步任务
    std::future<std::vector<cv::Point3d>> fut1 = std::async(std::launch::async, thread_func, filenames[0], chessboard_size, chessboard_num, std::ref(camera_1), "front");
    std::future<std::vector<cv::Point3d>> fut2 = std::async(std::launch::async, thread_func, filenames[1], chessboard_size, chessboard_num, std::ref(camera_2), "right");
    std::future<std::vector<cv::Point3d>> fut3 = std::async(std::launch::async, thread_func, filenames[2], chessboard_size, chessboard_num, std::ref(camera_3), "rear");
    std::future<std::vector<cv::Point3d>> fut4 = std::async(std::launch::async, thread_func, filenames[3], chessboard_size, chessboard_num, std::ref(camera_4), "left");
    // 主线程负责 Qt 事件循环，同时保持四路单目标定并行运行。
    const auto all_calibrations_ready = [&]()
    {
        const auto timeout = std::chrono::milliseconds(0);
        return fut1.wait_for(timeout) == std::future_status::ready &&
               fut2.wait_for(timeout) == std::future_status::ready &&
               fut3.wait_for(timeout) == std::future_status::ready &&
               fut4.wait_for(timeout) == std::future_status::ready;
    };
    while (!all_calibrations_ready())
    {
#if defined(TSCM_HAVE_GUI)
        if (display)
        {
            display->update();
            app->processEvents(QEventLoop::AllEvents, 10);
            continue;
        }
#endif
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
#if defined(TSCM_HAVE_GUI)
    if (display)
        display->update();
#endif

    // 等待任务完成并获取结果；此时不存在需要 join 的显示线程。
    std::vector<cv::Point3d> world_coordinates1 = fut1.get();
    std::vector<cv::Point3d> world_coordinates2 = fut2.get();
    std::vector<cv::Point3d> world_coordinates3 = fut3.get();
    std::vector<cv::Point3d> world_coordinates4 = fut4.get();

    // 将相机对象放入容器
    std::vector<TripleSphereCamera> cameras = {camera_1, camera_2, camera_3, camera_4};

    const std::array<const char *, 4> camera_roles{{"front", "right", "rear", "left"}};
    const std::array<std::pair<std::size_t, std::size_t>, 4> adjacent_pairs{{
        {0, 1}, {1, 2}, {2, 3}, {3, 0}}};
    std::array<int, 4> detections{};
    std::array<int, 4> common_observations{};
    for (std::size_t camera_index = 0; camera_index < cameras.size(); ++camera_index)
    {
        for (std::size_t frame_index = 0; frame_index < image_sets.size(); ++frame_index)
            if (cameras[camera_index].has_chessboard(frame_index))
                ++detections[camera_index];
        if (detections[camera_index] == 0)
        {
            std::cerr << "No checkerboard detections for " << camera_roles[camera_index] << std::endl;
            return 5;
        }
    }
    for (std::size_t pair_index = 0; pair_index < adjacent_pairs.size(); ++pair_index)
    {
        const auto [left_index, right_index] = adjacent_pairs[pair_index];
        for (std::size_t frame_index = 0; frame_index < image_sets.size(); ++frame_index)
        {
            if (cameras[left_index].has_chessboard(frame_index) &&
                cameras[right_index].has_chessboard(frame_index))
                ++common_observations[pair_index];
        }
        if (common_observations[pair_index] == 0)
        {
            std::cerr << "No common checkerboard observations for "
                      << camera_roles[left_index] << "-" << camera_roles[right_index]
                      << std::endl;
            return 6;
        }
    }

    MultiCalib mul_calib = MultiCalib(cameras, world_coordinates1);
    std::cout << green << "开始联合标定..." << reset << std::endl;
    std::cout << "多相机标定前..." << std::endl;
    for (int m = 0; m < mul_calib.cameras_.size(); m++)
    {
        std::vector<std::vector<cv::Point2d>> pixels = mul_calib.cameras_[m].pixels();
        double error = 0;
        int cnt = 0;
        for (int i = 0; i < mul_calib.chessboards_.size(); i++)
        {
            if (mul_calib.chessboards_[i].is_initial())
            {
                for (int j = 0; j < pixels[i].size(); j++)
                {
                    cv::Mat R = mul_calib.chessboards_[i].R();
                    cv::Mat t = mul_calib.chessboards_[i].t();
                    cv::Mat p = (cv::Mat_<double>(3, 1) << world_coordinates1[j].x, world_coordinates1[j].y, world_coordinates1[j].z);
                    p = R * p + t;
                    R = mul_calib.cameras_[m].R();
                    t = mul_calib.cameras_[m].t();
                    p = R * p + t;
                    double fx = mul_calib.cameras_[m].fx();
                    double fy = mul_calib.cameras_[m].fy();
                    double cx = mul_calib.cameras_[m].cx();
                    double cy = mul_calib.cameras_[m].cy();
                    double alpha = mul_calib.cameras_[m].alpha();
                    double lamda = mul_calib.cameras_[m].lamda();
                    double xi = mul_calib.cameras_[m].xi();
                    double b = mul_calib.cameras_[m].b();
                    double c = mul_calib.cameras_[m].c();
                    double X = p.at<double>(0, 0);
                    double Y = p.at<double>(1, 0);
                    double Z = p.at<double>(2, 0);
                    double d1 = std::sqrt(X * X + Y * Y + Z * Z);
                    double d2 = std::sqrt(X * X + Y * Y + std::pow(Z + xi * d1, 2));
                    double d3 = std::sqrt(X * X + Y * Y + std::pow(Z + xi * d1 + lamda * d2, 2));
                    double ksai = Z + xi * d1 + lamda * d2 + alpha / (1 - alpha) * d3;
                    double pixel_x = fx * X / ksai + b * Y / ksai + cx;
                    double pixel_y = c * X / ksai + fy * Y / ksai + cy;
                    error += std::sqrt((pixels[i][j].x - pixel_x) * (pixels[i][j].x - pixel_x) + (pixels[i][j].y - pixel_y) * (pixels[i][j].y - pixel_y));
                    cnt++;
                }
            }
        }
        std::cout << "camera_" << m << " 重投影误差：" << error / cnt << std::endl;
    }
    mul_calib.calibrate();
    mul_calib.show_result_simple();
    // mul_calib.show_result();

    // save calibration result
    const std::string yaml_filename = options.output_path.string();

    cv::FileStorage fs_write(yaml_filename, cv::FileStorage::WRITE);
    if (!fs_write.isOpened())
    {
        std::cerr << "Cannot open calibration output: " << yaml_filename << std::endl;
        return 7;
    }
    fs_write << "schema_version" << "tscm-physical-v3";
    fs_write << "transform_convention" << "T_A_B_maps_B_into_A";
    fs_write << "translation_unit" << "millimeter";
    fs_write << "camera_role_order" << "[" << "front" << "right" << "rear" << "left" << "]";
    fs_write << "target_columns" << options.target_columns;
    fs_write << "target_rows" << options.target_rows;
    fs_write << "square_size_mm" << options.square_size_mm;
    for (size_t i = 0; i < mul_calib.cameras_.size(); i++)
    {
        const std::string camera_name = "cam" + std::to_string(i);
        fs_write << camera_name << mul_calib.cameras_[i].intrinsic_matrix_;
        const CalibrationTransforms transforms = MakeCalibrationTransforms(
            mul_calib.cameras_[i].R(), mul_calib.cameras_[i].t());
        // Twc is the legacy board/runtime alias for the camera pose in rig.
        fs_write << ("Twc" + std::to_string(i)) << transforms.T_rig_camera;
        fs_write << ("T_rig_camera" + std::to_string(i))
                 << transforms.T_rig_camera;
        fs_write << ("T_camera_rig" + std::to_string(i))
                 << transforms.T_camera_rig;
    }
    fs_write.release();

    std::ofstream report(options.report_path);
    if (!report.is_open())
    {
        std::cerr << "Cannot open calibration report: " << options.report_path << std::endl;
        return 8;
    }
    report << "{\n"
           << "  \"schema_version\": \"tscm-report-v1\",\n"
           << "  \"image_sets\": " << image_sets.size() << ",\n"
           << "  \"target\": {\"columns\": " << options.target_columns
           << ", \"rows\": " << options.target_rows
           << ", \"square_size_mm\": " << options.square_size_mm << "},\n"
           << "  \"detections\": {\"front\": " << detections[0]
           << ", \"right\": " << detections[1]
           << ", \"rear\": " << detections[2]
           << ", \"left\": " << detections[3] << "},\n"
           << "  \"common_observations\": {\"front-right\": " << common_observations[0]
           << ", \"right-rear\": " << common_observations[1]
           << ", \"rear-left\": " << common_observations[2]
           << ", \"left-front\": " << common_observations[3] << "},\n"
           << "  \"mean_reprojection_error_px\": " << mul_calib.mean_reprojection_error_ << ",\n"
           << "  \"camera_mean_reprojection_error_px\": {\"front\": "
           << mul_calib.mean_reprojection_errors_[0]
           << ", \"right\": " << mul_calib.mean_reprojection_errors_[1]
           << ", \"rear\": " << mul_calib.mean_reprojection_errors_[2]
           << ", \"left\": " << mul_calib.mean_reprojection_errors_[3] << "}\n"
           << "}\n";
    report.close();

    std::cout << "标定完成！标定结果保存地址：" << std::endl;
    std::cout << yaml_filename << std::endl;

#if defined(TSCM_HAVE_GUI)
    if (display)
        display->close();
#endif

    return 0;
}

int main(int argc, char** argv) {
    try {
        return CalibrationMain(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "Calibration failed: " << error.what() << std::endl;
        return 9;
    }
}
