#include "monocular_calibration.hpp"
#include "findCorner.h"
#include "cout_style.h"
#include <algorithm>
#include <stdexcept>

std::vector<cv::Point3d> monocular_calib(std::vector<std::string> filenames, double chessboard_size, cv::Size chessboard_num, TripleSphereCamera &ts_camera, std::string window_name, const CalibrationPreview& preview)
{

    std::vector<cv::Point3d> world_coordinates;
    for (int u = 0; u < chessboard_num.height; u++)
    {
        for (int v = 0; v < chessboard_num.width; v++)
        {
            world_coordinates.push_back(cv::Point3d(v * chessboard_size, u * chessboard_size, 0));
        }
    }
    std::vector<bool> has_chessboard;
    cv::Size img_size;
    std::vector<std::vector<cv::Point2d>> pixel_coordinates;
    std::vector<std::string> imgs_filename;
    std::cout << blue << "检测角点..." << reset << std::endl;
    struct Chessboarder_t find_corner_chessboard;
    for (int i = 0; i < filenames.size(); i++)
    {
        cv::Mat img = cv::imread(filenames[i].data());
        if (img.empty())
            throw std::invalid_argument("Unreadable calibration image: " + filenames[i]);
        imgs_filename.push_back(filenames[i]);
        img_size = img.size();
        std::vector<cv::Point2d> pixels_per_image;
        find_corner_chessboard = findCorner(img, 4);
        if (find_corner_chessboard.chessboard.size() != 1 || find_corner_chessboard.chessboard[0].size() != chessboard_num)
        {
            has_chessboard.push_back(false);
            pixel_coordinates.push_back(pixels_per_image);
            continue;
        }
        has_chessboard.push_back(true);
        for (int u = 0; u < find_corner_chessboard.chessboard[0].rows; u++)
        {
            for (int v = 0; v < find_corner_chessboard.chessboard[0].cols; v++)
            {
                cv::circle(img, find_corner_chessboard.corners.p[find_corner_chessboard.chessboard[0].at<uint16_t>(u, v)], 5, cv::Scalar(0, 0, 255), 2);
                pixels_per_image.push_back(find_corner_chessboard.corners.p[find_corner_chessboard.chessboard[0].at<uint16_t>(u, v)]);
            }
        }

        pixel_coordinates.push_back(pixels_per_image);
        cv::line(img, pixels_per_image[0],
                 pixels_per_image[1], cv::Scalar(0, 255, 0), 2);
        cv::line(img, pixels_per_image[0],
                 pixels_per_image[chessboard_num.width], cv::Scalar(255, 0, 0), 2);

        if (preview) preview(window_name, img);
    }
    if (std::count(has_chessboard.begin(), has_chessboard.end(), true) < 3)
        throw std::runtime_error("Insufficient checkerboard detections for " + window_name + " (need at least 3)");
    if (!ts_camera.calibrate(pixel_coordinates, has_chessboard, world_coordinates, img_size, chessboard_num))
        throw std::runtime_error("Initial monocular solve failed for " + window_name);
    // 精细化角点
    std::vector<cv::Mat> Rts;
    Rts = ts_camera.Rt();
    std::cout << blue << "精细化角点..." << reset << std::endl;
    for (int i = 0; i < imgs_filename.size(); i++)
    {
        cv::Mat img = cv::imread(imgs_filename[i].data());
        cv::Mat chessboard_img = ts_camera.undistort_chessboard(img, i, chessboard_num, chessboard_size);
        if (chessboard_img.empty())
            continue;
        for (int u = 0; u < pixel_coordinates[i].size(); u++)
        {
            cv::circle(img, pixel_coordinates[i][u], 5, cv::Scalar(0, 0, 255), 2);
        }
        struct Chessboarder_t find_chessboard = findCorner(chessboard_img, 4);
        if (find_chessboard.chessboard.size() == 0 || find_chessboard.chessboard[0].size() != chessboard_num)
        {
            // 纠正翻转的棋盘，保证棋盘左上角是黑块（要求棋盘格行列数分别为奇数和偶数）
            cv::Mat gray;
            cv::cvtColor(chessboard_img, gray, cv::COLOR_BGR2GRAY);
            cv::Point2d p1(chessboard_size / 2, chessboard_size / 2);
            cv::Point2d p2(chessboard_size * 3 / 2, chessboard_size / 2);
            cv::Point2d p3(chessboard_size * 3 / 2, chessboard_size * 3 / 2);
            cv::Point2d p4(chessboard_size / 2, chessboard_size * 3 / 2);
            int gray1 = gray.at<uchar>(int(p1.y), int(p1.x));
            int gray2 = gray.at<uchar>(int(p2.y), int(p2.x));
            int gray3 = gray.at<uchar>(int(p3.y), int(p3.x));
            int gray4 = gray.at<uchar>(int(p4.y), int(p4.x));
            if (gray1 + gray3 > gray2 + gray4)
            {
                cv::flip(chessboard_img, chessboard_img, -1);
                std::vector<cv::Point2d> tmp = pixel_coordinates[i];
                for (int k = 0; k < pixel_coordinates[i].size(); k++)
                    pixel_coordinates[i][k] = tmp[pixel_coordinates[i].size() - 1 - k];
            }
            continue;
        }
        for (int u = 0; u < find_chessboard.chessboard[0].rows; u++)
        {
            for (int v = 0; v < find_chessboard.chessboard[0].cols; v++)
            {
                cv::Point2d new_corner = find_chessboard.corners.p[find_chessboard.chessboard[0].at<uint16_t>(u, v)];
                cv::circle(chessboard_img, new_corner, 5, cv::Scalar(0, 0, 255), 2);
                cv::Mat p = (cv::Mat_<double>(3, 1) << new_corner.x - chessboard_size, new_corner.y - chessboard_size, 1);
                p = Rts[i] * p;
                new_corner = ts_camera.project(p);
                pixel_coordinates[i][v + u * chessboard_num.width] = new_corner;
                cv::circle(img, new_corner, 2, cv::Scalar(0, 255, 0), 2);
            }
        }
        // 纠正翻转的棋盘，保证棋盘左上角是黑块（要求棋盘格行列数分别为奇数和偶数）
        cv::Mat gray;
        cv::cvtColor(chessboard_img, gray, cv::COLOR_BGR2GRAY);
        cv::Point2d p1(chessboard_size / 2, chessboard_size / 2);
        cv::Point2d p2(chessboard_size * 3 / 2, chessboard_size / 2);
        cv::Point2d p3(chessboard_size * 3 / 2, chessboard_size * 3 / 2);
        cv::Point2d p4(chessboard_size / 2, chessboard_size * 3 / 2);
        int gray1 = gray.at<uchar>(int(p1.y), int(p1.x));
        int gray2 = gray.at<uchar>(int(p2.y), int(p2.x));
        int gray3 = gray.at<uchar>(int(p3.y), int(p3.x));
        int gray4 = gray.at<uchar>(int(p4.y), int(p4.x));
        if (gray1 + gray3 > gray2 + gray4)
        {
            cv::flip(chessboard_img, chessboard_img, -1);
            std::vector<cv::Point2d> tmp = pixel_coordinates[i];
            for (int k = 0; k < pixel_coordinates[i].size(); k++)
                pixel_coordinates[i][k] = tmp[pixel_coordinates[i].size() - 1 - k];
        }

        if (preview) preview(window_name, chessboard_img);
    }
    if (!ts_camera.calibrate(pixel_coordinates, has_chessboard, world_coordinates, img_size, chessboard_num))
        throw std::runtime_error("Refined monocular solve failed for " + window_name);
    std::cout << yellow;
    std::cout << "fx:" << ts_camera.fx() << ", fy:" << ts_camera.fy() << ", cx:" << ts_camera.cx() << ", cy:" << ts_camera.cy() << ", xi:" << ts_camera.xi()
              << ", lamda:" << ts_camera.lamda() << ", alpha:" << ts_camera.alpha()
              << ", b:" << ts_camera.b() << ", c:" << ts_camera.c() << std::endl;
    std::cout << reset;

    Rts = ts_camera.Rt();
    double error = 0;
    int cnt = 0;
    for (int i = 0; i < Rts.size(); i++)
    {
        if (has_chessboard[i] == false)
            continue;
        cv::Mat img = cv::imread(filenames[i].data());
        cv::Mat chessboard_img = ts_camera.undistort_chessboard(img, i, chessboard_num, chessboard_size);
        for (int m = 0; m < chessboard_num.width; m++)
        {
            cv::line(chessboard_img, cv::Point(chessboard_size * (m + 1), 0),
                     cv::Point(chessboard_size * (m + 1), chessboard_size * (chessboard_num.height + 1)), cv::Scalar(0, 255, 0), 1);
        }
        for (int m = 0; m < chessboard_num.height; m++)
        {
            cv::line(chessboard_img, cv::Point(0, chessboard_size * (m + 1)),
                     cv::Point(chessboard_size * (chessboard_num.width + 1), chessboard_size * (m + 1)), cv::Scalar(0, 255, 0), 1);
        }
        for (int j = 0; j < pixel_coordinates[i].size(); j++)
        {
            cv::Point3d p = ts_camera.get_unit_sphere_coordinate(pixel_coordinates[i][j]);
            cv::Mat Rt = Rts[i];
            cv::Mat pp = (cv::Mat_<double>(3, 1) << p.x, p.y, p.z);
            pp = Rt.inv() * pp;
            cv::Point2d point(pp.at<double>(0) / pp.at<double>(2), pp.at<double>(1) / pp.at<double>(2));
            cv::circle(chessboard_img, point + cv::Point2d(chessboard_size, chessboard_size), 5, cv::Scalar(0, 0, 255), 2);
            int x = j % chessboard_num.width;
            int y = (j - x) / chessboard_num.width;
        }
        std::vector<cv::Point2d> pixels_reproject;
        ts_camera.Reproject(world_coordinates, Rts[i], pixels_reproject);
        for (int j = 0; j < pixels_reproject.size(); j++)
        {
            cv::circle(img, pixel_coordinates[i][j], 5, cv::Scalar(0, 0, 255), 2);
            cv::circle(img, pixels_reproject[j], 5, cv::Scalar(0, 255, 255), 2);
            cv::line(img, pixel_coordinates[i][0],
                     pixel_coordinates[i][1], cv::Scalar(0, 255, 0), 2);
            cv::line(img, pixel_coordinates[i][0],
                     pixel_coordinates[i][chessboard_num.width], cv::Scalar(255, 0, 0), 2);
            error += std::sqrt((pixels_reproject[j].x - pixel_coordinates[i][j].x) * (pixels_reproject[j].x - pixel_coordinates[i][j].x) +
                               (pixels_reproject[j].y - pixel_coordinates[i][j].y) * (pixels_reproject[j].y - pixel_coordinates[i][j].y));
            cnt++;
        }

        if (preview) preview(window_name, chessboard_img);
    }
    std::cout << yellow << "mean error: " << error / cnt << reset << std::endl;
    return world_coordinates;
}
