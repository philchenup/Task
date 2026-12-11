#include "MainWindow.h"

#include <QVBoxLayout>

namespace {
constexpr uint64_t kStaleMs = 300;
}

MainWindow::MainWindow(QWidget* parent)
    : QWidget(parent)
{
    setWindowTitle(QStringLiteral("数据 A"));
    setMinimumSize(360, 220);

    auto* title = new QLabel(QStringLiteral("数据 A"), this);
    QFont titleFont = font();
    titleFont.setPointSize(11);
    title->setFont(titleFont);

    valueLabel_ = new QLabel(QStringLiteral("--"), this);
    QFont valueFont = font();
    valueFont.setPointSize(48);
    valueFont.setWeight(QFont::DemiBold);
    valueLabel_->setFont(valueFont);
    valueLabel_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);

    metaLabel_ = new QLabel(this);
    statusLabel_ = new QLabel(this);
    statusLabel_->setWordWrap(true);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(28, 24, 28, 24);
    layout->setSpacing(8);
    layout->addWidget(title);
    layout->addWidget(valueLabel_);
    layout->addWidget(metaLabel_);
    layout->addStretch(1);
    layout->addWidget(statusLabel_);

    showWaiting();
    connect(&timer_, &QTimer::timeout, this, &MainWindow::poll);
    timer_.start(20);
}

void MainWindow::poll()
{
    if (!mapping_)
        mapping_ = CounterMapping::open();

    CounterView view;
    if (!mapping_ || !readCounter(mapping_.get(), view)) {
        if (!haveSample_)
            showWaiting();
        return;
    }

    const uint64_t now = counterMonoNs();
    const uint64_t ageMs = now >= view.monoNs ? (now - view.monoNs) / 1000000ull : 0;
    haveSample_ = true;
    showSample(view, ageMs, ageMs <= kStaleMs);
}

void MainWindow::showWaiting()
{
    valueLabel_->setText(QStringLiteral("--"));
    metaLabel_->setText(QStringLiteral("还没有读到共享内存"));
    statusLabel_->setText(QStringLiteral(
        "先启动 counter_writer。本窗口只读取，关闭它不会停止累计。"));
}

void MainWindow::showSample(const CounterView& view, uint64_t ageMs, bool live)
{
    valueLabel_->setText(QString::number(view.valueA));
    metaLabel_->setText(QStringLiteral("已重新累加 %1 次    序号 %2    %3 ms 前")
        .arg(view.wraps)
        .arg(view.seq / 2)
        .arg(ageMs));
    if (live) {
        statusLabel_->setText(QStringLiteral(
            "显示的是最新一拍。关闭本窗口只解除映射，counter_writer 继续累加。"));
    } else {
        statusLabel_->setText(QStringLiteral(
            "累计进程已经没有新数据。上面保留最后一次读到的 A。"));
    }
}
