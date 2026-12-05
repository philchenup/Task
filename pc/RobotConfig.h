/**
 * @file RobotConfig.h
 * @brief 批量焊接模板点位记录。继承 ct::CustomDialog。
 *
 * 三条记录过程放在页签里：焊接开始途径、焊接过程、焊接结束途径。
 * 记录时发出 sigRequestPoint，由主线程读取机器人当前位置后调用 slotApplyPoint。
 * 开始和结束途径点可以要关节或位姿；焊接起点、中间点、终点只要位姿。
 *
 * 主线程在界面线程上可以这样接：
 * connect(dialog, &RobotConfig::sigRequestPoint, window,
 *     [window, dialog](int token, utils::PointFrame frame) {
 *         utils::RobotPoint point;
 *         point.frame = frame;
 *         point.valid = true;
 *         // 按 frame 把当前反馈写入 value[6] 和 ext[3]
 *         dialog->slotApplyPoint(token, point);
 *     });
 * 主线程若不是界面线程，用 QueuedConnection 调用 slotApplyPoint。
 */
#ifndef ROBOTCONFIG_H
#define ROBOTCONFIG_H

#include "base/customdialog.h"
#include "utils/utils.h"

#include <QMetaType>

class QComboBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;
class QTableWidget;
class QWidget;

Q_DECLARE_METATYPE(utils::RobotPoint)
Q_DECLARE_METATYPE(utils::PointFrame)

class RobotConfig : public ct::CustomDialog
{
    Q_OBJECT

public:
    explicit RobotConfig(QWidget* parent = nullptr);

    const utils::WeldTemplate& weldTemplate() const;

signals:
    void sigRequestPoint(int token, utils::PointFrame frame);

public slots:
    void slotApplyPoint(int token, const utils::RobotPoint& point);

private slots:
    void onAddSeam();
    void onRemoveSeam();
    void onSeamChanged(int row);
    void onTypeChanged(int index);
    void onLoad();
    void onSave();

private:
    enum class CaptureTarget {
        None,
        Approach,
        Start,
        Middle,
        End,
        Depart
    };

    void buildUi();
    QWidget* makeWaypointPage(QComboBox*& frameBox, QTableWidget*& table, CaptureTarget target);
    QWidget* makeWeldPage();
    void reloadSeams(int select);
    void showSeam(int index);
    void updateTypeUi();
    void capture(CaptureTarget target, utils::PointFrame frame);
    void removeWaypoint(CaptureTarget target);
    void moveWaypoint(CaptureTarget target, int delta);
    void clearWaypoint(CaptureTarget target);
    void eraseSelected(std::vector<utils::RobotPoint>& points, QTableWidget* table);
    utils::WeldSeamRecord* currentSeam();

    utils::WeldTemplate m_data;
    int m_seamIndex = -1;
    int m_token = 0;
    int m_waitToken = -1;
    CaptureTarget m_capture = CaptureTarget::None;
    utils::PointFrame m_waitFrame = utils::PointFrame::Pose;
    bool m_filling = false;

    QLineEdit* m_templateName = nullptr;
    QLineEdit* m_seamName = nullptr;
    QLineEdit* m_filePath = nullptr;
    QListWidget* m_seamList = nullptr;
    QComboBox* m_approachFrame = nullptr;
    QComboBox* m_departFrame = nullptr;
    QComboBox* m_weldType = nullptr;
    QTableWidget* m_approachTable = nullptr;
    QTableWidget* m_departTable = nullptr;
    QTableWidget* m_middleTable = nullptr;
    QLabel* m_typeHint = nullptr;
    QLabel* m_startLabel = nullptr;
    QLabel* m_endLabel = nullptr;
    QWidget* m_middleBar = nullptr;
    QPushButton* m_middleRecord = nullptr;
};

#endif
