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
    void on_horizontalSlider_sliderMoved(int position);

private:
    Ui::MainWindow *ui;

    cv::Mat img_in;
    cv::Mat img_out;
};

#endif // MAINWINDOW_H
