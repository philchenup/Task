#pragma once

#include "CounterSnapshot.h"

#include <QLabel>
#include <QTimer>
#include <QWidget>

class MainWindow : public QWidget
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);

private slots:
    void poll();

private:
    void showWaiting();
    void showSample(const CounterView& view, uint64_t ageMs, bool live);

    CounterMapping mapping_;
    bool haveSample_ = false;
    QLabel* valueLabel_ = nullptr;
    QLabel* metaLabel_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QTimer timer_;
};
