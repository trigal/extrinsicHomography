//http://develnoter.blogspot.it/2012/05/integrating-opencv-in-qt-gui.html

#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "CVImageWidget.h"

#include <iostream>
#include <string>     // std::string, std::stof

#include <opencv2/opencv.hpp>

using namespace std;
using namespace cv;

cv::Mat getCameraRototraslation(float pitchCorrection, float yawCorrection, float rollCorrection, float dx, float dy, float dz)
{

    // First rotation matrix for CameraToWorld rotation  --------------------------------------------------
    float rot = - CV_PI / 2 + rollCorrection;
    cv::Mat R1 = (cv::Mat_<float>(4, 4) <<
                  1, 0,        0,         0,
                  0, cos(rot), -sin(rot), 0,
                  0, sin(rot), cos(rot),  0,
                  0, 0, 0,         1);

    //Create as many rotations as needed
    rot = CV_PI / 2 + yawCorrection;
    cv::Mat R2 = (cv::Mat_<float>(4, 4) <<
                  cos(rot),  0, sin(rot), 0,
                  0,         1, 0,        0,
                  -sin(rot), 0, cos(rot), 0,
                  0, 0, 0,        1);

    // homogeneous rotation matrix on X axis for roll correction ---------------------------------------
    cv::Mat R_theta = (cv::Mat_<float>(4, 4) <<
                       1, 0,           0,            0,
                       0, cos(-pitchCorrection), -sin(-pitchCorrection), 0,
                       0, sin(-pitchCorrection), cos(-pitchCorrection),  0,
                       0, 0, 0,            1);

    // Compose final rotation matrix
    cv::Mat R = Mat::zeros(4, 4, CV_32F);
    R = R1 * R2 * R_theta ;

    // traslation matrix for CameraToWord rotation ---------------------------------------------------------------------------------
    cv::Mat T = (cv::Mat_<float>(4, 4) <<
                 1, 0, 0, dx,
                 0, 1, 0, dy,
                 0, 0, 1, dz,
                 0, 0, 0, 1);

    // Compose rototraslation matrix
    cv::Mat RT = Mat::zeros(4, 4, CV_32F);
    RT = T * R ;

    return RT;
}
cv::Mat computeBEV(float dx_, float dy_, float dz_, float pitch_, float yaw_, float roll_, float focal, float cx, float cy, cv::Mat &inputImage)
{

    float dx, dy, dz, pitch, yaw, roll;

    dx = dx_;
    dy = dy_;
    dz = dz_;
    pitch = pitch_;
    yaw = yaw_;
    roll = roll_;

    //BEV parameters
    float bev_width = 1280;//700; // In Pixels!!
    float bev_height = 1024;//700; // In Pixels!!

    cv::Mat BEVImage;

    //Read image file

    //Create Camera Matrix K with intrinsic parameters
    cv::Mat K = (Mat_<float>(3, 4) <<
                 focal, 0, cx, 0,
                 0, focal, cy, 0,
                 0,  0,  1, 0);


    //Get the rototraslation CameraToWorld
    cv::Mat RT = getCameraRototraslation(pitch, yaw, roll, dx, dy, dz);

    //1st: create the 4 corners (p1, p2, p3, p4) of the rectangular area in the world frame (located on the road)
    //In homogeneous coordinates (in meters!)
    cv::Mat points_3d = (Mat_<float>(4, 4) <<
                         8, 8   , 30 , 30,
                         8 , -8 , -8 , 8,
                         0  , 0   , 0   , 0,
                         1  , 1   , 1   , 1);

    //2nd: create the 4 corners of the BEV image (in pixels!)
    cv::Mat points_bev = (Mat_<float>(2, 4) <<
                          0         , bev_width,
                          bev_width , 0,
                          bev_height, bev_height,
                          0         , 0);

    //Invert rototraslation (CameraToWorld -> WorldToCamera)
    cv::Mat WorldToCam = RT.inv();

    //Calculate the projection of the 3d points into the original image plane using the pinhole model
    cv::Mat points_2d = K * WorldToCam * points_3d ;

    //Normalize homogeneous 2d points
    for (int i = 0; i < 4; ++i)
    {
        points_2d.col(i) /= points_2d.at<float>(2, i);
    } ;

    //OpenCV stuff
    cv::Mat image_points = Mat::zeros(1, 4, CV_32FC2);
    cv::Mat world_points = Mat::zeros(1, 4, CV_32FC2);

    for (int i = 0; i < 4; ++i)
    {
        image_points.at<Vec2f>(0, i)[0] = points_2d.at<float>(0, i);
        image_points.at<Vec2f>(0, i)[1] = points_2d.at<float>(1, i);

        world_points.at<Vec2f>(0, i)[0] = points_bev.at<float>(0, i);
        world_points.at<Vec2f>(0, i)[1] = points_bev.at<float>(1, i);
    }

    //Compute Homography H
    cv::Mat H = cv::findHomography(image_points, world_points);

    //Create the BEV image
    warpPerspective(inputImage, BEVImage, H, cvSize(bev_width, bev_height), INTER_LINEAR);

    //namedWindow( "BEV", WINDOW_AUTOSIZE );// Create a window for display.

    return BEVImage;

}


MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent), ui(new Ui::MainWindow)
{
    ui->setupUi(this);

    dx = 0.0f;
    dy = 0.0f;
    dz = 1.65f; //altezza della camera da terra
    roll = 0.0f;
    pitch = -0.07f;
    yaw = -0.07f;

    ui->sliderX->setValue(0);
    ui->sliderY->setValue(0);
    ui->sliderZ->setValue((dz * 200 / 3) - 100);

    img_in = cv::imread("/tmp/calibration_image_20170803.png", true);

    // pitch è l'originale yaw in coordinate camera ...
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);

    CVImageWidget &cvwidgetA = *ui->opencvA;
    CVImageWidget &cvwidgetB  = *ui->opencvB;
    cvwidgetA.showImage(img_in);
    cvwidgetB.showImage(img_out);

}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::on_quitButton_clicked()
{
    QCoreApplication::quit();
}

void MainWindow::on_sliderX_sliderMoved(int position)
{
    dx = position / 10.0f;
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);
    ui->statusBar->showMessage("dx: " + QString::number(dx) + " dy: " + QString::number(dy) + " dz: " + QString::number(dz) + " roll: " + QString::number(roll) + "(" + QString::number(roll * 180.0f / M_PI, 'f', 2) + "°) pitch: " + QString::number(pitch) + "(" + QString::number(pitch * 180.0f / M_PI, 'f', 2) + "°) yaw: " + QString::number(yaw) + "(" + QString::number(yaw * 180.0f / M_PI, 'f', 2) + "°)"     );
    ui->opencvA->showImage(img_in);
    ui->opencvB->showImage(img_out);
}

void MainWindow::on_sliderY_sliderMoved(int position)
{
    dy = position / 10.0f;
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);
    ui->statusBar->showMessage("dx: " + QString::number(dx) + " dy: " + QString::number(dy) + " dz: " + QString::number(dz) + " roll: " + QString::number(roll) + "(" + QString::number(roll * 180.0f / M_PI, 'f', 2) + "°) pitch: " + QString::number(pitch) + "(" + QString::number(pitch * 180.0f / M_PI, 'f', 2) + "°) yaw: " + QString::number(yaw) + "(" + QString::number(yaw * 180.0f / M_PI, 'f', 2) + "°)"     );
    ui->opencvA->showImage(img_in);
    ui->opencvB->showImage(img_out);
}

void MainWindow::on_sliderZ_sliderMoved(int position)
{
    dz = position / 20.0f;
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);
    ui->statusBar->showMessage("dx: " + QString::number(dx) + " dy: " + QString::number(dy) + " dz: " + QString::number(dz) + " roll: " + QString::number(roll) + "(" + QString::number(roll * 180.0f / M_PI, 'f', 2) + "°) pitch: " + QString::number(pitch) + "(" + QString::number(pitch * 180.0f / M_PI, 'f', 2) + "°) yaw: " + QString::number(yaw) + "(" + QString::number(yaw * 180.0f / M_PI, 'f', 2) + "°)"     );
    ui->opencvA->showImage(img_in);
    ui->opencvB->showImage(img_out);
}

void MainWindow::on_sliderRoll_sliderMoved(int position)
{
    roll = position / 1000.0f;
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);
    ui->statusBar->showMessage("dx: " + QString::number(dx) + " dy: " + QString::number(dy) + " dz: " + QString::number(dz) + " roll: " + QString::number(roll) + "(" + QString::number(roll * 180.0f / M_PI, 'f', 2) + "°) pitch: " + QString::number(pitch) + "(" + QString::number(pitch * 180.0f / M_PI, 'f', 2) + "°) yaw: " + QString::number(yaw) + "(" + QString::number(yaw * 180.0f / M_PI, 'f', 2) + "°)"     );
    ui->opencvA->showImage(img_in);
    ui->opencvB->showImage(img_out);
}

void MainWindow::on_sliderPitch_sliderMoved(int position)
{
    pitch = position / 1000.0f;
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);
    ui->statusBar->showMessage("dx: " + QString::number(dx) + " dy: " + QString::number(dy) + " dz: " + QString::number(dz) + " roll: " + QString::number(roll) + "(" + QString::number(roll * 180.0f / M_PI, 'f', 2) + "°) pitch: " + QString::number(pitch) + "(" + QString::number(pitch * 180.0f / M_PI, 'f', 2) + "°) yaw: " + QString::number(yaw) + "(" + QString::number(yaw * 180.0f / M_PI, 'f', 2) + "°)"     );
    ui->opencvA->showImage(img_in);
    ui->opencvB->showImage(img_out);
}
void MainWindow::on_sliderYaw_sliderMoved(int position)
{
    yaw = position / 1000.0f;
    img_out = computeBEV(dx, dy, dz, pitch, yaw, roll, 1609.425052f, 626.603378f, 453.075294f, img_in);
    ui->statusBar->showMessage("dx: " + QString::number(dx) + " dy: " + QString::number(dy) + " dz: " + QString::number(dz) + " roll: " + QString::number(roll) + "(" + QString::number(roll * 180.0f / M_PI, 'f', 2) + "°) pitch: " + QString::number(pitch) + "(" + QString::number(pitch * 180.0f / M_PI, 'f', 2) + "°) yaw: " + QString::number(yaw) + "(" + QString::number(yaw * 180.0f / M_PI, 'f', 2) + "°)"     );
    ui->opencvA->showImage(img_in);
    ui->opencvB->showImage(img_out);
}
