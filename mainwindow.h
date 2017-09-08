#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <iostream>
#include <opencv2/opencv.hpp>

namespace Ui
{
class MainWindow;
}

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = 0);
    ~MainWindow();

private slots:
    void on_quitButton_clicked();
    void on_sliderX_sliderMoved(int position);
    void on_sliderY_sliderMoved(int position);
    void on_sliderZ_sliderMoved(int position);
    void on_sliderRoll_sliderMoved(int position);
    void on_sliderPitch_sliderMoved(int position);
    void on_sliderYaw_sliderMoved(int position);

private:
    Ui::MainWindow *ui;

    cv::Mat img_in;
    cv::Mat img_out;

    double dx, dy, dz, roll, pitch, yaw;
};

#endif // MAINWINDOW_H
