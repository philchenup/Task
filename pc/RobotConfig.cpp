/**
 * @file RobotConfig.cpp
 * @brief 批量焊接模板点位记录对话框。
 */
#include "RobotConfig.h"

#include <QAbstractItemView>
#include <QComboBox>
#include <QFileDialog>
#include <QFont>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMetaType>
#include <QPushButton>
#include <QTabWidget>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <utility>

namespace {

QString pointText(const utils::RobotPoint& point)
{
    const QStringList names = point.frame == utils::PointFrame::Joint
        ? QStringList{QStringLiteral("A1"), QStringLiteral("A2"), QStringLiteral("A3"),
            QStringLiteral("A4"), QStringLiteral("A5"), QStringLiteral("A6")}
        : QStringList{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z"),
            QStringLiteral("A"), QStringLiteral("B"), QStringLiteral("C")};
    QStringList parts;
    for (int i = 0; i < 6; ++i) {
        parts << QStringLiteral("%1=%2")
            .arg(names.at(i))
            .arg(point.value[static_cast<size_t>(i)], 0, 'f', 3);
    }
    parts << QStringLiteral("E1=%1").arg(point.ext[0], 0, 'f', 3);
    parts << QStringLiteral("E2=%1").arg(point.ext[1], 0, 'f', 3);
    parts << QStringLiteral("E3=%1").arg(point.ext[2], 0, 'f', 3);
    return parts.join(QLatin1Char(' '));
}

QString frameText(utils::PointFrame frame)
{
    return frame == utils::PointFrame::Joint
        ? QObject::tr("关节")
        : QObject::tr("位姿");
}

void fillTable(QTableWidget* table, const std::vector<utils::RobotPoint>& points)
{
    table->setRowCount(static_cast<int>(points.size()));
    for (int row = 0; row < table->rowCount(); ++row) {
        const utils::RobotPoint& point = points[static_cast<size_t>(row)];
        auto* indexItem = new QTableWidgetItem(QString::number(row + 1));
        auto* kindItem = new QTableWidgetItem(frameText(point.frame));
        kindItem->setSizeHint(QSize(80, qMax(kindItem->sizeHint().height(), 24)));
        auto* valueItem = new QTableWidgetItem(pointText(point));
        indexItem->setTextAlignment(Qt::AlignCenter);
        kindItem->setTextAlignment(Qt::AlignCenter);
        QTableWidgetItem* const items[] = {indexItem, kindItem, valueItem};
        for (int col = 0; col < 3; ++col) {
            items[col]->setFlags(items[col]->flags() & ~Qt::ItemIsEditable);
            table->setItem(row, col, items[col]);
        }
    }
}

void setPoseLabel(QLabel* label, const utils::RobotPoint& point)
{
    label->setText(point.valid ? pointText(point) : QObject::tr("未记录"));
}

QTableWidget* makePointTable(QWidget* parent)
{
    auto* table = new QTableWidget(0, 3, parent);
    table->setHorizontalHeaderLabels({
        QObject::tr("序号"),
        QObject::tr("类型"),
        QObject::tr("点位")
    });
    table->verticalHeader()->setVisible(false);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setAlternatingRowColors(true);
    table->setWordWrap(false);
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    return table;
}

}

RobotConfig::RobotConfig(QWidget* parent)
    : ct::CustomDialog(parent)
{
    qRegisterMetaType<utils::RobotPoint>("utils::RobotPoint");
    qRegisterMetaType<utils::PointFrame>("utils::PointFrame");
    setObjectName(QStringLiteral("RobotConfig"));
    buildUi();
    reloadSeams(-1);
}

const utils::WeldTemplate& RobotConfig::weldTemplate() const
{
    return m_data;
}

void RobotConfig::buildUi()
{
    setWindowTitle(tr("批量焊接模板"));
    resize(960, 640);
    QFont font(QStringLiteral("微软雅黑"));
    font.setPointSize(9);
    setFont(font);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(6);

    auto* nameRow = new QHBoxLayout;
    nameRow->addWidget(new QLabel(tr("模板名称"), this));
    m_templateName = new QLineEdit(this);
    nameRow->addWidget(m_templateName, 1);
    root->addLayout(nameRow);

    auto* body = new QHBoxLayout;
    m_seamList = new QListWidget(this);
    m_seamList->setFixedWidth(160);
    body->addWidget(m_seamList);

    auto* side = new QVBoxLayout;
    auto* seamRow = new QHBoxLayout;
    seamRow->addWidget(new QLabel(tr("焊缝"), this));
    m_seamName = new QLineEdit(this);
    auto* addSeam = new QPushButton(tr("添加焊缝"), this);
    auto* removeSeam = new QPushButton(tr("删除焊缝"), this);
    seamRow->addWidget(m_seamName, 1);
    seamRow->addWidget(addSeam);
    seamRow->addWidget(removeSeam);
    side->addLayout(seamRow);

    auto* tabs = new QTabWidget(this);
    tabs->addTab(makeWaypointPage(m_approachFrame, m_approachTable, CaptureTarget::Approach),
        tr("焊接开始途径"));
    tabs->addTab(makeWeldPage(), tr("焊接过程"));
    tabs->addTab(makeWaypointPage(m_departFrame, m_departTable, CaptureTarget::Depart),
        tr("焊接结束途径"));
    side->addWidget(tabs, 1);
    body->addLayout(side, 1);
    root->addLayout(body, 1);

    auto* fileRow = new QHBoxLayout;
    auto* loadButton = new QPushButton(tr("加载"), this);
    auto* saveButton = new QPushButton(tr("保存"), this);
    m_filePath = new QLineEdit(this);
    m_filePath->setReadOnly(true);
    fileRow->addWidget(loadButton);
    fileRow->addWidget(m_filePath, 1);
    fileRow->addWidget(saveButton);
    root->addLayout(fileRow);

    connect(m_templateName, &QLineEdit::textChanged, this, [this](const QString& text) {
        if (!m_filling)
            m_data.name = text.toStdString();
    });
    connect(m_seamName, &QLineEdit::textChanged, this, [this](const QString& text) {
        if (m_filling || !currentSeam())
            return;
        currentSeam()->name = text.toStdString();
        if (QListWidgetItem* item = m_seamList->item(m_seamIndex))
            item->setText(text);
    });
    connect(m_seamList, &QListWidget::currentRowChanged, this, &RobotConfig::onSeamChanged);
    connect(addSeam, &QPushButton::clicked, this, &RobotConfig::onAddSeam);
    connect(removeSeam, &QPushButton::clicked, this, &RobotConfig::onRemoveSeam);
    connect(loadButton, &QPushButton::clicked, this, &RobotConfig::onLoad);
    connect(saveButton, &QPushButton::clicked, this, &RobotConfig::onSave);
}

QWidget* RobotConfig::makeWaypointPage(QComboBox*& frameBox, QTableWidget*& table, CaptureTarget target)
{
    auto* page = new QWidget(this);
    auto* layout = new QVBoxLayout(page);
    auto* bar = new QHBoxLayout;

    frameBox = new QComboBox(page);
    frameBox->addItem(tr("位姿"));
    frameBox->addItem(tr("关节"));
    frameBox->setMinimumWidth(100);
    frameBox->setToolTip(tr("向主线程请求当前点时，选择返回关节或位姿"));

    auto* record = new QPushButton(tr("记录当前点"), page);
    auto* remove = new QPushButton(tr("删除"), page);
    auto* up = new QPushButton(tr("上移"), page);
    auto* down = new QPushButton(tr("下移"), page);
    auto* clear = new QPushButton(tr("清空"), page);
    record->setToolTip(tr("向主线程请求当前点位"));

    bar->addWidget(new QLabel(tr("返回"), page));
    bar->addWidget(frameBox);
    bar->addWidget(record);
    bar->addWidget(remove);
    bar->addWidget(up);
    bar->addWidget(down);
    bar->addWidget(clear);
    bar->addStretch(1);
    layout->addLayout(bar);

    table = makePointTable(page);
    layout->addWidget(table, 1);

    connect(record, &QPushButton::clicked, this, [this, target, frameBox]() {
        if (frameBox->currentIndex() < 0)
            return;
        capture(target, static_cast<utils::PointFrame>(frameBox->currentIndex()));
    });
    connect(remove, &QPushButton::clicked, this, [this, target]() { removeWaypoint(target); });
    connect(up, &QPushButton::clicked, this, [this, target]() { moveWaypoint(target, -1); });
    connect(down, &QPushButton::clicked, this, [this, target]() { moveWaypoint(target, 1); });
    connect(clear, &QPushButton::clicked, this, [this, target]() { clearWaypoint(target); });
    return page;
}

QWidget* RobotConfig::makeWeldPage()
{
    auto* page = new QWidget(this);
    auto* layout = new QVBoxLayout(page);

    auto* typeRow = new QHBoxLayout;
    m_weldType = new QComboBox(page);
    m_weldType->addItem(tr("直线焊缝"));
    m_weldType->addItem(tr("圆形焊缝"));
    m_weldType->addItem(tr("曲线焊缝"));
    typeRow->addWidget(new QLabel(tr("焊缝类型"), page));
    typeRow->addWidget(m_weldType);
    typeRow->addStretch(1);
    layout->addLayout(typeRow);

    m_typeHint = new QLabel(page);
    m_typeHint->setWordWrap(true);
    layout->addWidget(m_typeHint);

    auto addPoseRow = [this, page, layout](const QString& title, QLabel*& label, CaptureTarget target) {
        auto* row = new QHBoxLayout;
        auto* record = new QPushButton(tr("记录%1").arg(title), page);
        record->setToolTip(tr("向主线程请求当前位姿"));
        label = new QLabel(tr("未记录"), page);
        label->setWordWrap(true);
        label->setTextInteractionFlags(Qt::TextSelectableByMouse);
        row->addWidget(record);
        row->addWidget(label, 1);
        layout->addLayout(row);
        connect(record, &QPushButton::clicked, this, [this, target]() {
            capture(target, utils::PointFrame::Pose);
        });
    };
    addPoseRow(tr("起点"), m_startLabel, CaptureTarget::Start);

    m_middleBar = new QWidget(page);
    auto* midBar = new QHBoxLayout(m_middleBar);
    midBar->setContentsMargins(0, 0, 0, 0);
    m_middleRecord = new QPushButton(tr("记录中间点"), m_middleBar);
    auto* middleRemove = new QPushButton(tr("删除"), m_middleBar);
    auto* middleUp = new QPushButton(tr("上移"), m_middleBar);
    auto* middleDown = new QPushButton(tr("下移"), m_middleBar);
    auto* middleClear = new QPushButton(tr("清空"), m_middleBar);
    m_middleRecord->setToolTip(tr("向主线程请求当前位姿"));
    midBar->addWidget(new QLabel(tr("中间点"), m_middleBar));
    midBar->addWidget(m_middleRecord);
    midBar->addWidget(middleRemove);
    midBar->addWidget(middleUp);
    midBar->addWidget(middleDown);
    midBar->addWidget(middleClear);
    midBar->addStretch(1);
    layout->addWidget(m_middleBar);

    m_middleTable = makePointTable(page);
    layout->addWidget(m_middleTable, 1);
    addPoseRow(tr("终点"), m_endLabel, CaptureTarget::End);

    connect(m_weldType,
        static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
        this, &RobotConfig::onTypeChanged);
    connect(m_middleRecord, &QPushButton::clicked, this, [this]() {
        capture(CaptureTarget::Middle, utils::PointFrame::Pose);
    });
    connect(middleRemove, &QPushButton::clicked, this, [this]() {
        removeWaypoint(CaptureTarget::Middle);
    });
    connect(middleUp, &QPushButton::clicked, this, [this]() {
        moveWaypoint(CaptureTarget::Middle, -1);
    });
    connect(middleDown, &QPushButton::clicked, this, [this]() {
        moveWaypoint(CaptureTarget::Middle, 1);
    });
    connect(middleClear, &QPushButton::clicked, this, [this]() {
        clearWaypoint(CaptureTarget::Middle);
    });
    updateTypeUi();
    return page;
}

void RobotConfig::reloadSeams(int select)
{
    m_filling = true;
    m_seamList->clear();
    for (const utils::WeldSeamRecord& seam : m_data.seams)
        m_seamList->addItem(QString::fromStdString(seam.name));
    m_filling = false;

    if (select < 0 || select >= m_seamList->count()) {
        if (m_seamList->currentRow() != -1)
            m_seamList->setCurrentRow(-1);
        showSeam(-1);
        return;
    }
    if (m_seamList->currentRow() == select)
        showSeam(select);
    else
        m_seamList->setCurrentRow(select);
}

void RobotConfig::showSeam(int index)
{
    m_filling = true;
    m_seamIndex = index;
    const bool ok = currentSeam() != nullptr;
    m_seamName->setEnabled(ok);
    if (!ok) {
        m_seamName->clear();
        m_weldType->setCurrentIndex(0);
        fillTable(m_approachTable, {});
        fillTable(m_departTable, {});
        fillTable(m_middleTable, {});
        setPoseLabel(m_startLabel, {});
        setPoseLabel(m_endLabel, {});
        m_filling = false;
        updateTypeUi();
        return;
    }

    const utils::WeldSeamRecord& seam = *currentSeam();
    m_seamName->setText(QString::fromStdString(seam.name));
    m_weldType->setCurrentIndex(static_cast<int>(seam.type));
    fillTable(m_approachTable, seam.approach);
    fillTable(m_departTable, seam.depart);
    fillTable(m_middleTable, seam.middle);
    setPoseLabel(m_startLabel, seam.start);
    setPoseLabel(m_endLabel, seam.end);
    m_filling = false;
    updateTypeUi();
}

void RobotConfig::updateTypeUi()
{
    const int index = m_weldType ? m_weldType->currentIndex() : 0;
    const auto type = static_cast<utils::WeldSeamType>(index < 0 ? 0 : index);
    const bool line = type == utils::WeldSeamType::Line;
    const bool circle = type == utils::WeldSeamType::Circle;
    const utils::WeldSeamRecord* seam = currentSeam();
    const bool showMiddle = !line || (seam && !seam->middle.empty());

    m_middleBar->setVisible(showMiddle);
    m_middleRecord->setVisible(!line);
    m_middleTable->setVisible(showMiddle);

    if (line && seam && !seam->middle.empty())
        m_typeHint->setText(tr("直线焊缝只记录首尾位姿。请删除已有中间点后再保存。"));
    else if (line)
        m_typeHint->setText(tr("直线焊缝记录起点和终点位姿。"));
    else if (circle)
        m_typeHint->setText(tr("圆形焊缝记录起点、一个中间点、终点，三个点都是位姿。"));
    else
        m_typeHint->setText(tr("曲线焊缝记录起点和终点位姿，中间点可以继续追加。"));
}

void RobotConfig::capture(CaptureTarget target, utils::PointFrame frame)
{
    if (!currentSeam()) {
        printE(tr("请先添加焊缝"));
        return;
    }
    if (target == CaptureTarget::Middle && currentSeam()->type == utils::WeldSeamType::Line) {
        printE(tr("直线焊缝不记录中间点"));
        return;
    }
    m_capture = target;
    m_waitFrame = frame;
    m_waitToken = ++m_token;
    emit sigRequestPoint(m_waitToken, frame);
}

void RobotConfig::slotApplyPoint(int token, const utils::RobotPoint& point)
{
    if (token != m_waitToken || m_capture == CaptureTarget::None)
        return;

    const CaptureTarget target = m_capture;
    const utils::PointFrame frame = m_waitFrame;
    m_waitToken = -1;
    m_capture = CaptureTarget::None;

    utils::WeldSeamRecord* seam = currentSeam();
    if (!seam) {
        printE(tr("没有正在编辑的焊缝"));
        return;
    }
    if (!point.valid || point.frame != frame) {
        printE(tr("主线程返回的点位无效"));
        return;
    }

    switch (target) {
    case CaptureTarget::Approach:
        seam->approach.push_back(point);
        fillTable(m_approachTable, seam->approach);
        m_approachTable->selectRow(static_cast<int>(seam->approach.size()) - 1);
        break;
    case CaptureTarget::Depart:
        seam->depart.push_back(point);
        fillTable(m_departTable, seam->depart);
        m_departTable->selectRow(static_cast<int>(seam->depart.size()) - 1);
        break;
    case CaptureTarget::Start:
        seam->start = point;
        setPoseLabel(m_startLabel, point);
        break;
    case CaptureTarget::End:
        seam->end = point;
        setPoseLabel(m_endLabel, point);
        break;
    case CaptureTarget::Middle:
        if (seam->type == utils::WeldSeamType::Circle) {
            seam->middle.clear();
            seam->middle.push_back(point);
        } else if (seam->type == utils::WeldSeamType::Curve) {
            seam->middle.push_back(point);
        } else {
            printE(tr("直线焊缝不记录中间点"));
            return;
        }
        fillTable(m_middleTable, seam->middle);
        m_middleTable->selectRow(static_cast<int>(seam->middle.size()) - 1);
        updateTypeUi();
        break;
    case CaptureTarget::None:
        return;
    }

    printI(tr("已记录%1").arg(pointText(point)));
}

void RobotConfig::removeWaypoint(CaptureTarget target)
{
    utils::WeldSeamRecord* seam = currentSeam();
    if (!seam) {
        printE(tr("请先添加焊缝"));
        return;
    }
    if (target == CaptureTarget::Approach)
        eraseSelected(seam->approach, m_approachTable);
    else if (target == CaptureTarget::Depart)
        eraseSelected(seam->depart, m_departTable);
    else if (target == CaptureTarget::Middle) {
        eraseSelected(seam->middle, m_middleTable);
        updateTypeUi();
    }
}

void RobotConfig::moveWaypoint(CaptureTarget target, int delta)
{
    utils::WeldSeamRecord* seam = currentSeam();
    if (!seam)
        return;

    std::vector<utils::RobotPoint>* points = nullptr;
    QTableWidget* table = nullptr;
    if (target == CaptureTarget::Approach) {
        points = &seam->approach;
        table = m_approachTable;
    } else if (target == CaptureTarget::Depart) {
        points = &seam->depart;
        table = m_departTable;
    } else if (target == CaptureTarget::Middle) {
        points = &seam->middle;
        table = m_middleTable;
    }
    if (!points || !table)
        return;

    const int row = table->currentRow();
    const int next = row + delta;
    if (row < 0 || next < 0 || next >= static_cast<int>(points->size()))
        return;
    std::swap((*points)[static_cast<size_t>(row)], (*points)[static_cast<size_t>(next)]);
    fillTable(table, *points);
    table->selectRow(next);
}

void RobotConfig::clearWaypoint(CaptureTarget target)
{
    utils::WeldSeamRecord* seam = currentSeam();
    if (!seam) {
        printE(tr("请先添加焊缝"));
        return;
    }
    if (target == CaptureTarget::Approach) {
        seam->approach.clear();
        fillTable(m_approachTable, seam->approach);
    } else if (target == CaptureTarget::Depart) {
        seam->depart.clear();
        fillTable(m_departTable, seam->depart);
    } else if (target == CaptureTarget::Middle) {
        seam->middle.clear();
        fillTable(m_middleTable, seam->middle);
        updateTypeUi();
    }
}

void RobotConfig::eraseSelected(std::vector<utils::RobotPoint>& points, QTableWidget* table)
{
    const int row = table->currentRow();
    if (row < 0 || row >= static_cast<int>(points.size())) {
        printE(tr("请选择要删除的点"));
        return;
    }
    points.erase(points.begin() + row);
    fillTable(table, points);
    if (!points.empty())
        table->selectRow(std::min(row, static_cast<int>(points.size()) - 1));
}

utils::WeldSeamRecord* RobotConfig::currentSeam()
{
    if (m_seamIndex < 0 || m_seamIndex >= static_cast<int>(m_data.seams.size()))
        return nullptr;
    return &m_data.seams[static_cast<size_t>(m_seamIndex)];
}

void RobotConfig::onAddSeam()
{
    utils::WeldSeamRecord seam;
    seam.name = tr("焊缝%1").arg(static_cast<int>(m_data.seams.size()) + 1).toStdString();
    m_data.seams.push_back(std::move(seam));
    reloadSeams(static_cast<int>(m_data.seams.size()) - 1);
}

void RobotConfig::onRemoveSeam()
{
    if (!currentSeam())
        return;
    const int removed = m_seamIndex;
    m_data.seams.erase(m_data.seams.begin() + removed);
    int next = -1;
    if (!m_data.seams.empty())
        next = std::min(removed, static_cast<int>(m_data.seams.size()) - 1);
    reloadSeams(next);
}

void RobotConfig::onSeamChanged(int row)
{
    if (!m_filling)
        showSeam(row);
}

void RobotConfig::onTypeChanged(int index)
{
    if (m_filling || index < 0)
        return;
    if (utils::WeldSeamRecord* seam = currentSeam())
        seam->type = static_cast<utils::WeldSeamType>(index);
    updateTypeUi();
}

void RobotConfig::onLoad()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        tr("打开焊接模板"),
        QStringLiteral("./config/weld/"),
        tr("Json File (*.json);;所有文件 (*)"));
    if (path.isEmpty()) {
        printE(tr("未选择有效的模板文件"));
        return;
    }

    utils::WeldTemplate data;
    std::string error;
    if (!utils::loadWeldTemplate(path.toStdString(), data, error)) {
        printE(tr("读取失败：%1").arg(QString::fromStdString(error)));
        return;
    }

    m_data = std::move(data);
    m_filePath->setText(path);
    m_filling = true;
    m_templateName->setText(QString::fromStdString(m_data.name));
    m_filling = false;
    reloadSeams(m_data.seams.empty() ? -1 : 0);
    printI(tr("焊接模板已加载：%1").arg(path));
}

void RobotConfig::onSave()
{
    QString path = m_filePath->text();
    if (path.isEmpty()) {
        path = QFileDialog::getSaveFileName(
            this,
            tr("保存焊接模板"),
            QStringLiteral("./config/weld/template.json"),
            tr("Json File (*.json);;所有文件 (*)"));
        if (path.isEmpty()) {
            printE(tr("未选择保存文件"));
            return;
        }
        m_filePath->setText(path);
    }

    std::string error;
    if (!utils::saveWeldTemplate(path.toStdString(), m_data, error)) {
        printE(tr("保存失败：%1").arg(QString::fromStdString(error)));
        return;
    }
    printI(tr("焊接模板已保存：%1").arg(path));
}
