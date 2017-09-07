#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "CVImageWidget.h"

#include <opencv2/opencv.hpp>



MainWindow::MainWindow(QWidget *parent) :
    QMainWindow(parent),
    ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    cv::Mat image = cv::imread("/tmp/augusto.jpg", true);
    CVImageWidget &opencv = *ui->opencv;
    opencv.showImage(image);


}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::on_quitButton_clicked()
{
    QCoreApplication::quit();
}
