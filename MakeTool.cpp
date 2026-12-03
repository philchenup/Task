/**
 * @file HandEyeCalib.cpp
 * @author philchen
 * @version 3.0
 * @date 2026-03-10
 */
#include "MakeTool.h"
#include "ui_MakeTool.h"
#include "MathUtils.h"
#include <QDesktopServices> 
#include <QUrl>
#include <fstream>
#include <QTextCodec>
#include "vtk_nlohmannjson.h"
#include VTK_NLOHMANN_JSON(json.hpp)
#include <QDateTime>
#include <QEvent>
#include <QFileDialog>
#include <QApplication>
#include <QScreen>
#include <QMessageBox>
#include <random>
#include <vtkNew.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkPolyDataMapper.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSphereSource.h>
#include <vtkAutoInit.h>
#include "vtkMove/mySWInteractorStyle.h"
#include <vtkCallbackCommand.h>
#include <vtkConeSource.h>
#include <vtkTransform.h>
#include <vtkProperty.h>
#include <vtkTransformFilter.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/filters/voxel_grid.h>
#include <vtkVertexGlyphFilter.h>
#include <pcl/common/common.h>
#include <vtkMath.h>
#include <vtkCellArray.h>
#include <vtkTriangle.h>
#include <vtkOpenGLRenderWindow.h>
#include <vtkOpenGLState.h>
#include "utils/utils.h"
#include "tool/CylindricalHoleDetector.h"
#include "tool/HPR.h"

namespace
{
    QString decodeClassFile(const QByteArray& raw)
    {
        QByteArray data = raw;
        if (data.startsWith("\xEF\xBB\xBF"))
            data.remove(0, 3);

        const QString utf8 = QString::fromUtf8(data);
        if (!utf8.contains(QChar(0xFFFD)))
            return utf8;

        if (QTextCodec* codec = QTextCodec::codecForName("GB18030"))
            return codec->toUnicode(data);
        return utf8;
    }

    QStringList classNamesFromText(const QString& text)
    {
        QStringList names;
        const QStringList lines = text.split(QLatin1Char('\n'));
        for (QString line : lines) {
            if (line.endsWith(QLatin1Char('\r')))
                line.chop(1);
            line = line.trimmed();
            if (!line.isEmpty())
                names.append(line);
        }
        return names;
    }

    QTableWidgetItem* makeCell(const QString& text, Qt::Alignment alignment)
    {
        auto* item = new QTableWidgetItem(text);
        item->setTextAlignment(alignment);
        item->setFlags(Qt::ItemIsSelectable | Qt::ItemIsEnabled);
        return item;
    }
} // namespace

namespace {

    class VtkWidgetGlStateFilter : public QObject
    {
    public:
        explicit VtkWidgetGlStateFilter(QVTKOpenGLNativeWidget* widget)
            : QObject(widget), widget(widget) {
        }

    protected:
        bool eventFilter(QObject* watched, QEvent* event) override
        {
            const auto type = event->type();
            if (type == QEvent::MouseButtonPress || type == QEvent::Wheel || type == QEvent::Show) {
                if (widget->isValid()) {
                    widget->makeCurrent();
                }
                if (auto* renWin = vtkOpenGLRenderWindow::SafeDownCast(widget->renderWindow())) {
                    if (renWin->GetState()) {
                        renWin->GetState()->Reset();
                    }
                }
            }
            return QObject::eventFilter(watched, event);
        }

    private:
        QVTKOpenGLNativeWidget* widget;
    };

} // namespace

#define Create(type,name) vtkNew<type> name

VTK_MODULE_INIT(vtkRenderingOpenGL2)
VTK_MODULE_INIT(vtkInteractionStyle)
VTK_MODULE_INIT(vtkRenderingFreeType)

#define ACTOR_POINTER_ROLE Qt::UserRole + 1
#define GRASP_DATA_ROLE   Qt::UserRole + 2

using json = nlohmann::json;

Eigen::Matrix4d graspInCamMatrix;
Eigen::Matrix4d multiGraspInCamMatrix;

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(SphereData, X, Y, Z, w, x, y, z)


auto printTransformCallback = [](vtkObject* caller, long unsigned int eventId, void* clientData, void* callData) {
    auto actor = static_cast<vtkActor*>(clientData);
    double finalMatrixArray[16];
    actor->GetMatrix(finalMatrixArray);

    static double lastMatrixArray[16] = { 0 };
    bool hasChanged = false;
    const double tolerance = 1e-4;

    for (int i = 0; i < 16; ++i) {
        if (std::abs(lastMatrixArray[i] - finalMatrixArray[i]) > tolerance) {
            hasChanged = true;
            break;
        }
    }

    if (hasChanged) {
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                graspInCamMatrix(i, j) = finalMatrixArray[i * 4 + j];
            }
        }
        std::memcpy(lastMatrixArray, finalMatrixArray, sizeof(lastMatrixArray));
    }
    };

auto printTransformCallback_multi = [](vtkObject* caller, long unsigned int eventId, void* clientData, void* callData) {
    auto actor = static_cast<vtkActor*>(clientData);
    double finalMatrixArray[16];
    actor->GetMatrix(finalMatrixArray);

    static double lastMatrixArray[16] = { 0 };
    bool hasChanged = false;
    const double tolerance = 1e-4;

    for (int i = 0; i < 16; ++i) {
        if (std::abs(lastMatrixArray[i] - finalMatrixArray[i]) > tolerance) {
            hasChanged = true;
            break;
        }
    }

    if (hasChanged) {
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                multiGraspInCamMatrix(i, j) = finalMatrixArray[i * 4 + j];
            }
        }
        std::memcpy(lastMatrixArray, finalMatrixArray, sizeof(lastMatrixArray));
    }
    };

MakeTool::MakeTool(QWidget* parent) :CustomDialog(parent),
ui(new Ui::MakeTool),
tool_cloud(new ct::Cloud()),
cad_cloud(new ct::Cloud()),
post_cloud(new ct::Cloud()),
m_timer(new QTimer(this)),
m_timer_1(new QTimer(this)),
m_timer_2(new QTimer(this)),
mu(new MathUtils),
currentSelectedActor(nullptr),
m_viewer(nullptr),
current_item(nullptr)
{
    ui->setupUi(this);

    if (ui == nullptr) {
        ui = new Ui::MakeTool();
    }

    ui->stackedWidget->setContentsMargins(0, 0, 3, 3);
    ui->stackedWidget->setCurrentIndex(0);
    ui->tcpStackWidget->setCurrentIndex(0);

    // toolSettingWidget

    ui->capEulerBtn->setChecked(true);
    ui->capStackWidget->setCurrentIndex(0);

    ui->gEulerBtn->setChecked(true);
    ui->gStackWidget->setCurrentIndex(0);

    ui->step1Btn->setChecked(true);
    ui->eulerTcpBtn->setChecked(true);

    connect(ui->step1Btn, &QPushButton::clicked, this, [&]() {
        ui->stackedWidget->setCurrentIndex(0);
        m_timer->stop();
        m_timer_1->stop();
        });
    connect(ui->step2Btn, &QPushButton::clicked, this, [this]() {
        ui->stackedWidget->setCurrentIndex(1);
        m_timer->start(100);
        m_timer_1->stop();
        });
    connect(ui->step3Btn, &QPushButton::clicked, this, [this]() {
        ui->stackedWidget->setCurrentIndex(2);
        m_timer->stop();
        m_timer_1->start(100);
        });
    connect(ui->stackedWidget, &QStackedWidget::currentChanged, this, [this](int) { activateVisibleVtkWidgets(); });
    connect(ui->toolSettingWidget, &QStackedWidget::currentChanged, this, [this](int) { activateVisibleVtkWidgets(); });
    connect(ui->cadSettingWidget, &QStackedWidget::currentChanged, this, [this](int) { activateVisibleVtkWidgets(); });

    connect(ui->eulerTcpBtn, &QPushButton::clicked, this, [&]() { ui->tcpStackWidget->setCurrentIndex(0); });
    connect(ui->quatTcpBtn, &QPushButton::clicked, this, [&]() { ui->tcpStackWidget->setCurrentIndex(1); });
    connect(ui->rotvecTcpBtn, &QPushButton::clicked, this, [&]() { ui->tcpStackWidget->setCurrentIndex(2); });

    connect(ui->cadeulerTcpBtn, &QPushButton::clicked, this, [&]() { ui->cadtcpStackWidget->setCurrentIndex(0); });
    connect(ui->cadquatTcpBtn, &QPushButton::clicked, this, [&]() { ui->cadtcpStackWidget->setCurrentIndex(1); });
    connect(ui->cadrotvecTcpBtn, &QPushButton::clicked, this, [&]() { ui->cadtcpStackWidget->setCurrentIndex(2); });

    connect(ui->gEulerBtn, &QPushButton::clicked, this, [&]() { ui->gStackWidget->setCurrentIndex(0); });
    connect(ui->gQuatBtn, &QPushButton::clicked, this, [&]() { ui->gStackWidget->setCurrentIndex(1); });
    connect(ui->gRotBtn, &QPushButton::clicked, this, [&]() { ui->gStackWidget->setCurrentIndex(2); });

    connect(ui->capEulerBtn, &QPushButton::clicked, this, [&]() { ui->capStackWidget->setCurrentIndex(0); });
    connect(ui->quatcapBtn, &QPushButton::clicked, this, [&]() { ui->capStackWidget->setCurrentIndex(1); });
    connect(ui->rotveccapBtn, &QPushButton::clicked, this, [&]() { ui->capStackWidget->setCurrentIndex(2); });

    connect(ui->cadcapEulerBtn, &QPushButton::clicked, this, [&]() { ui->cadcapStackWidget->setCurrentIndex(0); });
    connect(ui->cadquatcapBtn, &QPushButton::clicked, this, [&]() { ui->cadcapStackWidget->setCurrentIndex(1); });
    connect(ui->cadrotveccapBtn, &QPushButton::clicked, this, [&]() { ui->cadcapStackWidget->setCurrentIndex(2); });

    connect(ui->IsExistTcpBtn, &QPushButton::clicked, this, [&]() { ui->tcpExistWidget->setCurrentIndex(0); });
    connect(ui->NotExistTcpBtn, &QPushButton::clicked, this, [&]() { ui->tcpExistWidget->setCurrentIndex(1); });

    ui->toolSettingWidget->setContentsMargins(0, 0, 0, 0);
    ui->toolSettingWidget->setCurrentIndex(0);
    connect(ui->makeToolComb, QOverload<int>::of(&QComboBox::currentIndexChanged),
        ui->toolSettingWidget, &QStackedWidget::setCurrentIndex);

    connect(ui->proTypeComb, QOverload<int>::of(&QComboBox::currentIndexChanged),
        ui->proTypeWidget, &QStackedWidget::setCurrentIndex);


    ui->cadSettingWidget->setContentsMargins(0, 0, 0, 0);
    ui->cadSettingWidget->setCurrentIndex(0);
    connect(ui->cadStep1Btn, &QPushButton::clicked, this, [&]() { ui->cadSettingWidget->setCurrentIndex(0); });
    connect(ui->cadStep2Btn, &QPushButton::clicked, this, [&]() { ui->cadSettingWidget->setCurrentIndex(1); });

    ui->cadcapStackWidget->setContentsMargins(0, 0, 0, 0);
    ui->cadtcpStackWidget->setContentsMargins(0, 0, 0, 0);

    ui->IsExistTcpBtn->setChecked(true);
    ui->tcpExistWidget->setCurrentIndex(0);

    graspInCamMatrix = Eigen::Matrix4d::Identity();
    multiGraspInCamMatrix = Eigen::Matrix4d::Identity();

    ui->graspListWidget->setStyleSheet(
        "QListWidget { background-color: white; }"
        "QListWidget::item { background-color: white; color: black; border: 1px solid #ddd; }"
        "QListWidget::item:selected { background-color: #cce0ff; color: black; }"
        "QListWidget::item:hover { background-color: #f0f0f0; }"
    );
    ui->graspListWidget->setAutoScroll(false);

    connect(ui->graspListWidget, &QListWidget::itemClicked, this, &MakeTool::onListItemClicked);

    connect(ui->cadGraspListWidget, &QListWidget::itemClicked, this, &MakeTool::onCadListItemClicked);

    //connect(ui->globalOffCheck, &QCheckBox::toggled, this, [this](bool checked) {startGlobalChange = checked; });

    connect(m_timer, &QTimer::timeout, this, &MakeTool::timerHandle);
    connect(m_timer_1, &QTimer::timeout, this, &MakeTool::timer1Handle);
    connect(m_timer_2, &QTimer::timeout, this, &MakeTool::timer2Handle);

    ui->graspListWidget->setContextMenuPolicy(Qt::CustomContextMenu);

    connect(ui->graspListWidget, &QListWidget::customContextMenuRequested, this, &MakeTool::onCustomContextMenuRequested);

    initVtkWindow();

    applyTableStyle();
}

MakeTool::~MakeTool()
{
    m_timer->stop();
    if (m_timer != nullptr) {
        delete m_timer;
    }

    m_timer_1->stop();
    if (m_timer_1 != nullptr) {
        delete m_timer_1;
    }

    m_timer_2->stop();
    if (m_timer_2 != nullptr) {
        delete m_timer_2;
    }

    // viewer 和 cadqvtkWidget 共用同一个 render window，先释放 viewer。
    m_viewer.reset();

    if (ui != nullptr) {
        delete ui;
    }
    if (mu != nullptr) {
        delete mu;
    }
}

void MakeTool::initVtkWindow() {

    ui->cadqvtkWidget->setEnabled(true);
    ui->cadqvtkWidget->setFocusPolicy(Qt::StrongFocus);
    ui->cadqvtkWidget->installEventFilter(new VtkWidgetGlStateFilter(ui->cadqvtkWidget));

    // 用控件自己的 render window，和抓取点共用 renderer_cad_grasp。
    // 不调用 setRenderWindow / setupInteractor：控件还在隐藏页时，这两处会 Initialize 并立刻 Render。
    vtkRenderWindow* cadWindow = ui->cadqvtkWidget->renderWindow();
    const int cadWidth = cadWindow->GetSize()[0];
    const int cadHeight = cadWindow->GetSize()[1];
    const int cadPosX = cadWindow->GetPosition()[0];
    const int cadPosY = cadWindow->GetPosition()[1];

    vtkSmartPointer<vtkRenderer> cadRenderer = renderer_cad_grasp.GetPointer();
    vtkSmartPointer<vtkRenderWindow> cadRenderWindow = cadWindow;
    m_viewer.reset(new pcl::visualization::PCLVisualizer(cadRenderer, cadRenderWindow, "cad_viewer", false));
    cadWindow->SetSize(cadWidth, cadHeight);
    cadWindow->SetPosition(cadPosX, cadPosY);
    m_viewer->setBackgroundColor(0.8, 0.8, 0.8);
    m_viewer->setShowFPS(false);

    vtkNew<mySWInteractorStyle> style_cad;
    ui->cadqvtkWidget->interactor()->SetInteractorStyle(style_cad);

    ui->toolqvtkWidget->setEnabled(true);
    ui->toolqvtkWidget->setFocusPolicy(Qt::StrongFocus);
    ui->toolqvtkWidget->renderWindow()->AddRenderer(render_tool);
    ui->toolqvtkWidget->installEventFilter(new VtkWidgetGlStateFilter(ui->toolqvtkWidget));
    // 控件自己已经创建并绑定了 QVTKInteractor。这里控件还在隐藏页，
    // 再调用 SetRenderWindow / Initialize 会立刻 Render，把 FBO 建到错误的上下文上。
    vtkNew<mySWInteractorStyle> style;
    ui->toolqvtkWidget->interactor()->SetInteractorStyle(style);

    ui->qvtkWidget->setEnabled(true);
    ui->qvtkWidget->setFocusPolicy(Qt::StrongFocus);
    ui->qvtkWidget->renderWindow()->AddRenderer(renderer_grasp);
    ui->qvtkWidget->installEventFilter(new VtkWidgetGlStateFilter(ui->qvtkWidget));
    vtkNew<mySWInteractorStyle> style_1;
    ui->qvtkWidget->interactor()->SetInteractorStyle(style_1);

    transformCallback_multi->SetCallback(printTransformCallback_multi);
}

void MakeTool::activateVtkWidget(QVTKOpenGLNativeWidget* widget)
{
    if (!widget || !widget->renderWindow() || !widget->isVisible()) {
        return;
    }

    if (widget->isValid()) {
        widget->makeCurrent();
    }

    if (auto* renWin = vtkOpenGLRenderWindow::SafeDownCast(widget->renderWindow())) {
        renWin->SetForceMakeCurrent();
        if (renWin->GetState()) {
            renWin->GetState()->Reset();
        }
    }

    if (auto* iren = widget->interactor()) {
        if (!iren->GetInitialized()) {
            iren->Initialize();
        }
        iren->Enable();
        const QSize sz = widget->size() * widget->devicePixelRatioF();
        if (sz.width() > 0 && sz.height() > 0) {
            iren->UpdateSize(sz.width(), sz.height());
        }
    }

    widget->renderWindow()->Render();
    widget->update();
}

void MakeTool::activateVisibleVtkWidgets()
{
    ui->cadqvtkWidget->releaseMouse();
    ui->toolqvtkWidget->releaseMouse();
    ui->qvtkWidget->releaseMouse();
    QTimer::singleShot(0, this, [this]() {
        activateVtkWidget(ui->cadqvtkWidget);
        activateVtkWidget(ui->toolqvtkWidget);
        activateVtkWidget(ui->qvtkWidget);
        });
}

void MakeTool::updateGraspCloudActor()
{
    if (!tool_cloud || tool_cloud->size() == 0) {
        return;
    }

    initPcd(tool_cloud, graspCloudActor);
    graspCloudActor->SetPickable(0);
    if (!renderer_grasp->HasViewProp(graspCloudActor)) {
        renderer_grasp->AddActor(graspCloudActor);
    }
}

void MakeTool::initDragPoint(const vtkNew<vtkMatrix4x4>& matrix, vtkNew<vtkActor>& actor) {

    Create(vtkSphereSource, source);
    source->SetCenter(0.0, 0.0, 0.0);
    source->SetRadius(3.0);
    source->SetPhiResolution(100);
    source->SetThetaResolution(100);
    source->Update();

    vtkNew<vtkTransform> transform;
    transform->SetMatrix(matrix);

    Create(vtkPolyDataMapper, mapper);
    mapper->SetInputConnection(source->GetOutputPort());
    actor->SetMapper(mapper);
    actor->GetProperty()->SetColor(1.0, 1.0, 1.0);
    actor->SetUserTransform(transform);

    return;
}

void MakeTool::initPcd(const ct::Cloud::Ptr& cloud, vtkNew<vtkActor>& pointCloudActor) {
    if (cloud->size() < 0) {
        printE("Input Make Tool Template Pcd is Null, please check the input!");
        return;
    }

    vtkNew<vtkPoints> vtk_points;
    for (const auto& point : cloud->points)
    {
        vtk_points->InsertNextPoint(point.x, point.y, point.z);
    }

    vtkNew<vtkPolyData> vtk_cloud_data;
    vtk_cloud_data->SetPoints(vtk_points);

    vtkNew<vtkVertexGlyphFilter> glyphFilter;
    glyphFilter->SetInputData(vtk_cloud_data);
    glyphFilter->Update();

    // 2c. 创建点云的 Mapper 和 Actor
    vtkNew<vtkPolyDataMapper> pointCloudMapper;
    pointCloudMapper->SetInputData(glyphFilter->GetOutput());

    pointCloudActor->SetMapper(pointCloudMapper);
    pointCloudActor->GetProperty()->SetPointSize(2.0); // 设置点的大小
    pointCloudActor->GetProperty()->SetColor(0.0, 1.0, 0.0); // 设置点云颜色为绿色
}

void MakeTool::initMesh(const pcl::PolygonMesh& mesh, vtkNew<vtkActor>& meshActor) {
    // Direct VTK surface from PolygonMesh topology — do NOT use VertexGlyphFilter / point cloud.
    const auto& cloud = mesh.cloud;
    const std::size_t n_points = static_cast<std::size_t>(cloud.width) * cloud.height;
    if (mesh.polygons.empty() || n_points == 0 || cloud.data.empty()) {
        printE("Input PolygonMesh is Null, please check the input!");
        return;
    }

    const int x_idx = pcl::getFieldIndex(cloud, "x");
    const int y_idx = pcl::getFieldIndex(cloud, "y");
    const int z_idx = pcl::getFieldIndex(cloud, "z");
    if (x_idx < 0 || y_idx < 0 || z_idx < 0) {
        printE("PolygonMesh cloud missing x/y/z fields!");
        return;
    }

    const std::size_t x_off = cloud.fields[x_idx].offset;
    const std::size_t y_off = cloud.fields[y_idx].offset;
    const std::size_t z_off = cloud.fields[z_idx].offset;
    const std::size_t step = cloud.point_step;

    vtkNew<vtkPoints> vtk_points;
    vtk_points->SetDataTypeToFloat();
    vtk_points->SetNumberOfPoints(static_cast<vtkIdType>(n_points));
    for (std::size_t i = 0; i < n_points; ++i) {
        const std::uint8_t* ptr = cloud.data.data() + i * step;
        float x = 0.f, y = 0.f, z = 0.f;
        std::memcpy(&x, ptr + x_off, sizeof(float));
        std::memcpy(&y, ptr + y_off, sizeof(float));
        std::memcpy(&z, ptr + z_off, sizeof(float));
        vtk_points->SetPoint(static_cast<vtkIdType>(i), x, y, z);
    }

    vtkNew<vtkCellArray> vtk_polygons;
    for (const auto& poly : mesh.polygons) {
        if (poly.vertices.size() < 3) {
            continue;
        }
        // Fan-triangulate n-gons → triangles (surface cells, not points).
        for (std::size_t k = 1; k + 1 < poly.vertices.size(); ++k) {
            vtkNew<vtkTriangle> triangle;
            triangle->GetPointIds()->SetId(0, static_cast<vtkIdType>(poly.vertices[0]));
            triangle->GetPointIds()->SetId(1, static_cast<vtkIdType>(poly.vertices[k]));
            triangle->GetPointIds()->SetId(2, static_cast<vtkIdType>(poly.vertices[k + 1]));
            vtk_polygons->InsertNextCell(triangle);
        }
    }

    if (vtk_polygons->GetNumberOfCells() == 0) {
        printE("PolygonMesh has no valid triangles!");
        return;
    }

    vtkNew<vtkPolyData> vtk_mesh_data;
    vtk_mesh_data->SetPoints(vtk_points);
    vtk_mesh_data->SetPolys(vtk_polygons);  // surface mesh

    vtkNew<vtkPolyDataMapper> meshMapper;
    meshMapper->SetInputData(vtk_mesh_data);
    meshMapper->ScalarVisibilityOff();

    meshActor->SetMapper(meshMapper);
    meshActor->GetProperty()->SetRepresentationToSurface();
    meshActor->GetProperty()->SetColor(0.75, 0.75, 0.8);
    meshActor->GetProperty()->SetOpacity(1.0);
    meshActor->GetProperty()->SetInterpolationToFlat();
}

void MakeTool::on_loadToolkitBtn_clicked() {
    QString filepath = QFileDialog::getOpenFileName(this, tr("Get Json"), "./config/toolkit/", "Json(*.Json)");
    if (filepath.isEmpty()) {
        printE("Load toolkit Path File Failed!");
        return;
    }

    ui->toolkitPath->setText(filepath);

    loadVisionConfig(filepath.toStdString());

    return;
}

void MakeTool::on_loadPcdBtn_clicked() {
    QString filepath = QFileDialog::getOpenFileName(this, tr("Get PointCloud"), "", "ply(*.ply)");
    if (filepath.isEmpty()) {
        printE("Load Pcd Path File Failed!");
        return;
    }

    if (pcl::io::loadPLYFile<pcl::PointXYZRGBNormal>(filepath.toStdString(), *tool_cloud) == -1) {
        printE("Load Pcd Failed!");
        return;
    }

    ui->pcdPathEdit->setText(filepath);
    return;
}

void MakeTool::on_flushBtn_clicked() {
    if (tool_cloud->size() == 0) {
        printE("Load Pcd Failed!");
        return;
    }

    if (cones != nullptr) {
        render_tool->RemoveActor(cones);
    }
    if (pointCloudActor != nullptr) {
        render_tool->RemoveActor(pointCloudActor);
    }

    vtkNew<vtkMatrix4x4> vtk_matrix;
    GetTargetInCam(vtk_matrix);

    initDragPoint(vtk_matrix, cones);
    render_tool->AddActor(cones);
    cones->AddPosition(0, 0, 0.0001);

    initPcd(tool_cloud, pointCloudActor);
    pointCloudActor->SetPickable(0);
    render_tool->AddActor(pointCloudActor);

    vtkNew<vtkCallbackCommand> transformCallback;
    transformCallback->SetCallback(printTransformCallback);
    transformCallback->SetClientData(cones);
    if (render_tool) {
        render_tool->RemoveObserver(transformCallback);
        render_tool->AddObserver(vtkCommand::EndEvent, transformCallback);
    }

    if (renderer_grasp->HasViewProp(graspCloudActor)) {
        updateGraspCloudActor();
    }

    render_tool->ResetCamera();
    ui->toolqvtkWidget->renderWindow()->Render();

    return;
}

void MakeTool::GetTargetInCam(vtkNew<vtkMatrix4x4>& vtk_matrix) {
    Flange2Cam = GetFlange2CamMatrix();

    CapBase2Flange = GetCapBase2FlangeMatrix();

    GraspBase2Flange = GetGraspBase2FlangeMatrix();

    Flange2Tcp = GetFlange2TcpMatrix();

    Eigen::Affine3d targetInCam = Eigen::Affine3d::Identity();
    if (ui->handEyeComb->currentIndex() == 0) {
        targetInCam = Flange2Cam.inverse() * CapBase2Flange.inverse() * GraspBase2Flange * Flange2Tcp;
    }
    else {
        targetInCam = Flange2Cam.inverse() * GraspBase2Flange * Flange2Tcp;
    }

    const Eigen::Matrix4d& eigen_matrix = targetInCam.matrix();

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            vtk_matrix->SetElement(i, j, eigen_matrix(i, j));
        }
    }

    return;
}

Eigen::Affine3d MakeTool::GetFlange2TcpMatrix() {

    if (ui->IsExistTcpBtn->isChecked()) {
        QString filename = ui->tcpCalibEdit->text();
        Eigen::Affine3d transform_tcp = readQuatPoseFromJson(filename.toStdString());
        return transform_tcp;
    }

    double tcpX = ui->tcpXspin->value();
    double tcpY = ui->tcpYspin->value();
    double tcpZ = ui->tcpZspin->value();

    RotateType rt;
    if (ui->eulerTcpBtn->isChecked()) {
        rt = RotateType::Euler;
    }
    else if (ui->quatTcpBtn->isChecked()) {
        rt = RotateType::Quat;
    }
    else {
        rt = RotateType::RotateVec;
    }

    Eigen::Vector3d pos = Eigen::Vector3d(tcpX, tcpY, tcpZ);
    QString order = ui->tcpEulerComb->currentText();
    Eigen::Matrix3d matrix;
    if (rt == RotateType::Euler) {
        Eigen::Vector3d euler_angle = Eigen::Vector3d(ui->tcpAngleX->value(), ui->tcpAngleY->value(), ui->tcpAngleZ->value());
        Eigen::Vector3d euler_rad = euler_angle;
        if (ui->tcpeulerTypeComb->currentIndex() == 0) {
            euler_rad = mu->deg2radVec(euler_angle);
        }
        matrix = mu->eulerToMatrix(euler_rad, order.toStdString());
    }
    else if (rt == RotateType::Quat) {
        // w x y z
        Eigen::Quaterniond q = Eigen::Quaterniond(ui->tcpwspin->value(), ui->tcpxspin->value(),
            ui->tcpyspin->value(), ui->tcpzspin->value());
        matrix = mu->quaternionToMatrix(q);
    }
    else if (rt == RotateType::RotateVec) {
        Eigen::Vector3d rotate_vec = Eigen::Vector3d(ui->rotxSpin->value(), ui->rotySpin->value(), ui->rotzSpin->value());
        Eigen::Vector3d rot_vec_rad = rotate_vec;
        if (ui->tcpRotTypeComb->currentIndex() == 0) {
            rot_vec_rad = mu->deg2radVec(rotate_vec);
        }
        matrix = mu->rotVecToMatrix(rot_vec_rad);
    }
    Eigen::Affine3d transform = Eigen::Affine3d::Identity();
    transform.linear() = matrix;
    transform.translation() = pos;

    return transform;
}

Eigen::Affine3d MakeTool::GetGraspBase2FlangeMatrix() {
    double gXSpin = ui->gXSpin->value();
    double gYSpin = ui->gYSpin->value();
    double gZSpin = ui->gZSpin->value();

    RotateType rt;
    if (ui->gEulerBtn->isChecked()) {
        rt = RotateType::Euler;
    }
    else if (ui->gQuatBtn->isChecked()) {
        rt = RotateType::Quat;
    }
    else {
        rt = RotateType::RotateVec;
    }

    Eigen::Vector3d pos = Eigen::Vector3d(gXSpin, gYSpin, gZSpin);
    QString order = ui->gEulerComb->currentText();
    Eigen::Matrix3d matrix;
    if (rt == RotateType::Euler) {
        Eigen::Vector3d euler_angle = Eigen::Vector3d(ui->geulerxspin->value(), ui->geuleryspin->value(), ui->geulerzspin->value());
        Eigen::Vector3d euler_rad = euler_angle;
        if (ui->geulertypeComb->currentIndex() == 0) {
            euler_rad = mu->deg2radVec(euler_angle);
        }
        matrix = mu->eulerToMatrix(euler_rad, order.toStdString());
    }
    else if (rt == RotateType::Quat) {
        // w x y z
        Eigen::Quaterniond q = Eigen::Quaterniond(ui->gquatwspin->value(), ui->gquatxspin->value(),
            ui->gquatyspin->value(), ui->gquatzspin->value());
        matrix = mu->quaternionToMatrix(q);
    }
    else if (rt == RotateType::RotateVec) {
        Eigen::Vector3d rotate_vec = Eigen::Vector3d(ui->grotxspin->value(), ui->grotyspin->value(), ui->grotzspin->value());
        Eigen::Vector3d rot_vec_rad = rotate_vec;
        if (ui->grotTypeComb->currentIndex() == 0) {
            rot_vec_rad = mu->deg2radVec(rotate_vec);
        }
        matrix = mu->rotVecToMatrix(rot_vec_rad);
    }
    Eigen::Affine3d transform = Eigen::Affine3d::Identity();
    transform.linear() = matrix;
    transform.translation() = pos;

    return transform;
}

Eigen::Affine3d MakeTool::GetCapBase2FlangeMatrix() {
    double capXspin = ui->capXspin->value();
    double capYspin = ui->capYspin->value();
    double capZspin = ui->capZspin->value();

    RotateType rt;
    if (ui->capEulerBtn->isChecked()) {
        rt = RotateType::Euler;
    }
    else if (ui->quatcapBtn->isChecked()) {
        rt = RotateType::Quat;
    }
    else {
        rt = RotateType::RotateVec;
    }

    Eigen::Vector3d pos = Eigen::Vector3d(capXspin, capYspin, capZspin);
    QString order = ui->capEulerComb->currentText();
    Eigen::Matrix3d matrix;
    if (rt == RotateType::Euler) {
        Eigen::Vector3d euler_angle = Eigen::Vector3d(ui->capAngleX->value(), ui->capAngleY->value(), ui->capAngleZ->value());
        Eigen::Vector3d euler_rad = euler_angle;
        if (ui->capeulerTypeComb->currentIndex() == 0) {
            euler_rad = mu->deg2radVec(euler_angle);
        }
        matrix = mu->eulerToMatrix(euler_rad, order.toStdString());
    }
    else if (rt == RotateType::Quat) {
        // w x y z
        Eigen::Quaterniond q = Eigen::Quaterniond(ui->capwspin->value(), ui->capxspin->value(),
            ui->capyspin->value(), ui->capzspin->value());
        matrix = mu->quaternionToMatrix(q);
    }
    else if (rt == RotateType::RotateVec) {
        Eigen::Vector3d rotate_vec = Eigen::Vector3d(ui->caprotxSpin->value(), ui->caprotySpin->value(), ui->caprotzSpin->value());
        Eigen::Vector3d rot_vec_rad = rotate_vec;
        if (ui->caprotTypeComb->currentIndex() == 0) {
            rot_vec_rad = mu->deg2radVec(rotate_vec);
        }
        matrix = mu->rotVecToMatrix(rot_vec_rad);
    }
    Eigen::Affine3d transform = Eigen::Affine3d::Identity();
    transform.linear() = matrix;
    transform.translation() = pos;

    return transform;
}

Eigen::Affine3d MakeTool::GetFlange2CamMatrix() {
    QString filename = ui->calibEyeFilePath->text();

    Eigen::Affine3d transform_handeye = readQuatPoseFromJson(filename.toStdString());

    return transform_handeye;
}

void MakeTool::timerHandle() {
    Eigen::Matrix3d rotation_matrix = graspInCamMatrix.block<3, 3>(0, 0);
    Eigen::Quaterniond quaternion = Eigen::Quaterniond(rotation_matrix);

    ui->toolXspin->setValue(graspInCamMatrix(0, 3));
    ui->toolYspin->setValue(graspInCamMatrix(1, 3));
    ui->toolZspin->setValue(graspInCamMatrix(2, 3));

    ui->toolwspin->setValue(quaternion.w());
    ui->toolxspin->setValue(quaternion.x());
    ui->toolyspin->setValue(quaternion.y());
    ui->toolzspin->setValue(quaternion.z());
}

void MakeTool::timer1Handle() {

    QListWidgetItem* item = nullptr;
    for (int i = 0; i < ui->graspListWidget->count(); ++i) {
        if (ui->graspListWidget->item(i) == current_item) {
            item = current_item;
            break;
        }
    }
    if (!item) {
        current_item = nullptr;
        return;
    }

    Eigen::Matrix3d rotation_matrix = multiGraspInCamMatrix.block<3, 3>(0, 0);
    Eigen::Quaterniond quaternion = Eigen::Quaterniond(rotation_matrix);

    // if (quaternion.w() == 1 && quaternion.x() == 0 && quaternion.y() == 0 && quaternion.z() == 0) return;

    SphereData data;
    data.X = multiGraspInCamMatrix(0, 3);
    data.Y = multiGraspInCamMatrix(1, 3);
    data.Z = multiGraspInCamMatrix(2, 3);

    data.w = quaternion.w();
    data.x = quaternion.x();
    data.y = quaternion.y();
    data.z = quaternion.z();

    QVariantList pose;
    pose << data.X << data.Y << data.Z << data.w << data.x << data.y << data.z;

    current_item->setData(GRASP_DATA_ROLE, pose);
    updateSpinboxes(data);
}

void MakeTool::timer2Handle() {

    QListWidgetItem* item = nullptr;
    for (int i = 0; i < ui->cadGraspListWidget->count(); ++i) {
        if (ui->cadGraspListWidget->item(i) == current_item) {
            item = current_item;
            break;
        }
    }
    if (!item) {
        current_item = nullptr;
        return;
    }

    Eigen::Matrix3d rotation_matrix = multiGraspInCamMatrix.block<3, 3>(0, 0);
    Eigen::Quaterniond quaternion = Eigen::Quaterniond(rotation_matrix);

    // if (quaternion.w() == 1 && quaternion.x() == 0 && quaternion.y() == 0 && quaternion.z() == 0) return;

    SphereData data;
    data.X = multiGraspInCamMatrix(0, 3);
    data.Y = multiGraspInCamMatrix(1, 3);
    data.Z = multiGraspInCamMatrix(2, 3);

    data.w = quaternion.w();
    data.x = quaternion.x();
    data.y = quaternion.y();
    data.z = quaternion.z();

    QVariantList pose;
    pose << data.X << data.Y << data.Z << data.w << data.x << data.y << data.z;

    current_item->setData(GRASP_DATA_ROLE, pose);
    updateCadSpinboxes(data);
}

void MakeTool::on_updateTcpBtn_clicked() {
    // Flange2Tcp
    Eigen::Affine3d cam2target = Eigen::Affine3d::Identity();
    Eigen::Quaterniond q = Eigen::Quaterniond(ui->toolwspin->value(), ui->toolxspin->value(), ui->toolyspin->value(), ui->toolzspin->value());
    cam2target.linear() = mu->quaternionToMatrix(q);
    cam2target.translation() = Eigen::Vector3d(ui->toolXspin->value(), ui->toolYspin->value(), ui->toolZspin->value());

    Flange2Tcp = GraspBase2Flange.inverse() * CapBase2Flange * Flange2Cam * cam2target;

    Eigen::Quaterniond new_q = mu->matrixToQuaternion(Flange2Tcp.linear());

    ui->tcpXspin->setValue(Flange2Tcp.translation().x());
    ui->tcpYspin->setValue(Flange2Tcp.translation().y());
    ui->tcpZspin->setValue(Flange2Tcp.translation().z());

    ui->tcpwspin->setValue(new_q.w());
    ui->tcpxspin->setValue(new_q.x());
    ui->tcpyspin->setValue(new_q.y());
    ui->tcpzspin->setValue(new_q.z());
}

void MakeTool::on_loadTcpBtn_clicked() {
    QString filepath = QFileDialog::getOpenFileName(this, tr("Get Tcp CalibFile"), "./config/tcp/", "Json (*.json)");
    if (filepath.isEmpty()) {
        printE("Load Tcp calibration json file failed!");
        return;
    }
    ui->tcpCalibEdit->setText(filepath);
}

void MakeTool::on_loadHandeyePathBtn_clicked() {
    QString filepath = QFileDialog::getOpenFileName(this, tr("Get HandEye CalibFile"), "./config/handeye/", "Json (*.json)");
    if (filepath.isEmpty()) {
        printE("Load Tcp calibration json file failed!");
        return;
    }

    ui->calibEyeFilePath->setText(filepath);
}

void MakeTool::GetSingleGraspPoint(SphereData& data) {

    if (ui->gpointXspin->value() == 0 && ui->gpointYspin->value() == 0 && ui->gpointZspin->value() == 0) {
        data.X = ui->toolXspin->value();
        data.Y = ui->toolYspin->value();
        data.Z = ui->toolZspin->value();

        data.w = ui->toolwspin->value();
        data.x = ui->toolxspin->value();
        data.y = ui->toolyspin->value();
        data.z = ui->toolzspin->value();
    }
    else {
        data.X = ui->gpointXspin->value();
        data.Y = ui->gpointYspin->value();
        data.Z = ui->gpointZspin->value();
        data.w = ui->gpointwspin->value();
        data.x = ui->gpointxspin->value();
        data.y = ui->gpointyspin->value();
        data.z = ui->gpointzspin->value();
    }

    return;
}

void MakeTool::autoAddGraspPoint(const SphereData& data) {
    int count = ui->graspListWidget->count();

    vtkNew<vtkActor> new_actor;
    createSphereActor(data, new_actor);

    if (count == 0) {
        updateGraspCloudActor();
    }
    renderer_grasp->AddActor(new_actor);
    allActors.push_back(new_actor);

    max_count = count + 1;
    if (last_max_count >= max_count) {
        max_count = last_max_count + 1;
    }
    last_max_count = max_count;

    auto* item = new QListWidgetItem(QString(u8"GraspPoint_%1").arg(max_count));
    item->setFlags(item->flags() | Qt::ItemIsDragEnabled | Qt::ItemIsSelectable | Qt::ItemIsEnabled);

    item->setData(ACTOR_POINTER_ROLE, QVariant::fromValue<void*>(new_actor));
    item->setData(GRASP_DATA_ROLE, QVariant::fromValue(data));

    ui->graspListWidget->addItem(item);
    ui->graspListWidget->setCurrentItem(item);
    onListItemClicked(item);

    renderer_grasp->ResetCamera();
    ui->qvtkWidget->renderWindow()->Render();
}

void MakeTool::autoCadAddGraspPoint(const SphereData& data) {
    int count = ui->cadGraspListWidget->count();

    vtkNew<vtkActor> new_actor;
    createSphereActor(data, new_actor);

    if (count == 0 && cadMeshActor != nullptr) {
        renderer_cad_grasp->AddActor(cadMeshActor);
    }
    renderer_cad_grasp->AddActor(new_actor);
    allActors.push_back(new_actor);

    auto* item = new QListWidgetItem(QString(u8"GraspPoint_%1").arg(count + 1));
    item->setFlags(item->flags() | Qt::ItemIsDragEnabled | Qt::ItemIsSelectable | Qt::ItemIsEnabled);

    item->setData(ACTOR_POINTER_ROLE, QVariant::fromValue<void*>(new_actor));
    item->setData(GRASP_DATA_ROLE, QVariant::fromValue(data));

    ui->cadGraspListWidget->addItem(item);
    ui->cadGraspListWidget->setCurrentItem(item);
    onCadListItemClicked(item);

    renderer_cad_grasp->ResetCamera();
    ui->cadqvtkWidget->update();
}

void MakeTool::on_newGraspBtn_clicked() {
    int count = ui->graspListWidget->count();

    std::random_device rd;
    std::uniform_real_distribution<double> dist(2.0, 8.0);
    double random_double_1 = dist(rd);
    double random_double_2 = dist(rd);
    double random_double_3 = dist(rd);

    SphereData singleToolPoint;
    if (count == 0) {
        GetSingleGraspPoint(singleToolPoint);
    }
    else {
        GetSingleGraspPoint(singleToolPoint);
        singleToolPoint.X += random_double_1;
        singleToolPoint.Y += random_double_2;
        singleToolPoint.Z += random_double_3;
    }

    vtkNew<vtkActor> new_actor;
    createSphereActor(singleToolPoint, new_actor);

    if (count == 0) {
        updateGraspCloudActor();
    }
    renderer_grasp->AddActor(new_actor);
    allActors.push_back(new_actor);

    max_count = count + 1;
    if (last_max_count >= max_count) {
        max_count = last_max_count + 1;
    }
    last_max_count = max_count;

    auto* item = new QListWidgetItem(QString(u8"GraspPoint_%1").arg(max_count));
    item->setFlags(item->flags() | Qt::ItemIsDragEnabled | Qt::ItemIsSelectable | Qt::ItemIsEnabled);

    item->setData(ACTOR_POINTER_ROLE, QVariant::fromValue<void*>(new_actor));
    item->setData(GRASP_DATA_ROLE, QVariant::fromValue(singleToolPoint));

    ui->graspListWidget->addItem(item);
    ui->graspListWidget->setCurrentItem(item);
    onListItemClicked(item);

    renderer_grasp->ResetCamera();
    ui->qvtkWidget->renderWindow()->Render();
}

void MakeTool::createSphereActor(const SphereData& data, vtkNew<vtkActor>& actor) {

    Eigen::Quaterniond q = Eigen::Quaterniond(data.w, data.x, data.y, data.z);
    Eigen::Matrix3d matrix = mu->quaternionToMatrix(q);
    Eigen::Vector3d pos = Eigen::Vector3d(data.X, data.Y, data.Z);
    Eigen::Affine3d transform_actor = Eigen::Affine3d::Identity();
    transform_actor.linear() = matrix;
    transform_actor.translation() = pos;

    vtkNew<vtkMatrix4x4> vtk_matrix;
    const Eigen::Matrix4d& eigen_matrix = transform_actor.matrix();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            vtk_matrix->SetElement(i, j, eigen_matrix(i, j));
        }
    }

    Create(vtkSphereSource, source);
    source->SetCenter(0.0, 0.0, 0.0);
    source->SetRadius(3.0);
    source->SetPhiResolution(100);
    source->SetThetaResolution(100);
    source->Update();

    vtkNew<vtkTransform> transform;
    transform->SetMatrix(vtk_matrix);

    Create(vtkPolyDataMapper, mapper);
    mapper->SetInputConnection(source->GetOutputPort());
    actor->SetMapper(mapper);
    actor->GetProperty()->SetColor(1.0, 1.0, 1.0);
    actor->SetUserTransform(transform);

    return;
}

void MakeTool::updateSphereActor(const SphereData& data, vtkActor* actor) {

    Eigen::Quaterniond q = Eigen::Quaterniond(data.w, data.x, data.y, data.z);
    Eigen::Matrix3d matrix = mu->quaternionToMatrix(q);
    Eigen::Vector3d pos = Eigen::Vector3d(data.X, data.Y, data.Z);
    Eigen::Affine3d transform_actor = Eigen::Affine3d::Identity();
    transform_actor.linear() = matrix;
    transform_actor.translation() = pos;

    vtkNew<vtkMatrix4x4> vtk_matrix;
    const Eigen::Matrix4d& eigen_matrix = transform_actor.matrix();
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            vtk_matrix->SetElement(i, j, eigen_matrix(i, j));
        }
    }

    vtkNew<vtkTransform> transform;
    transform->SetMatrix(vtk_matrix);
    actor->SetUserTransform(transform);

    return;
}

void MakeTool::onListItemClicked(QListWidgetItem* item) {
    if (!item) return;

    if (!m_timer_1->isActive()) {
        m_timer_1->start(100);
    }

    if (currentSelectedActor) {
        currentSelectedActor->GetProperty()->SetColor(1.0, 1.0, 1.0); // White
    }

    for (auto& actor : allActors) {
        actor->SetPickable(0);
    }
    current_item = item;
    QVariant actorVar = item->data(ACTOR_POINTER_ROLE);
    if (!actorVar.isNull()) {
        vtkActor* clickedActor = static_cast<vtkActor*>(actorVar.value<void*>());
        if (clickedActor) {
            clickedActor->GetProperty()->SetColor(1.0, 0.0, 0.0);
            currentSelectedActor = clickedActor;
            clickedActor->SetPickable(1);
        }
    }

    transformCallback_multi->SetClientData(currentSelectedActor);
    if (renderer_grasp) {
        renderer_grasp->RemoveObserver(transformCallback_multi);
        renderer_grasp->AddObserver(vtkCommand::EndEvent, transformCallback_multi);
    }

    QVariant dataVar = item->data(GRASP_DATA_ROLE);
    if (!dataVar.isNull()) {
        SphereData data = dataVar.value<SphereData>();
        updateSpinboxes(data);
    }
    ui->qvtkWidget->renderWindow()->Render();
}

void MakeTool::onCadListItemClicked(QListWidgetItem* item) {
    if (!item) return;

    if (!m_timer_2->isActive()) {
        m_timer_2->start(100);
    }

    if (currentSelectedActor) {
        currentSelectedActor->GetProperty()->SetColor(1.0, 1.0, 1.0); // White
    }

    for (auto& actor : allActors) {
        actor->SetPickable(0);
    }
    current_item = item;
    QVariant actorVar = item->data(ACTOR_POINTER_ROLE);
    if (!actorVar.isNull()) {
        vtkActor* clickedActor = static_cast<vtkActor*>(actorVar.value<void*>());
        if (clickedActor) {
            clickedActor->GetProperty()->SetColor(1.0, 0.0, 0.0);
            currentSelectedActor = clickedActor;
            clickedActor->SetPickable(1);
        }
    }

    transformCallback_multi->SetClientData(currentSelectedActor);
    if (renderer_cad_grasp) {
        renderer_cad_grasp->RemoveObserver(transformCallback_multi);
        renderer_cad_grasp->AddObserver(vtkCommand::EndEvent, transformCallback_multi);
    }

    QVariant dataVar = item->data(GRASP_DATA_ROLE);
    if (!dataVar.isNull()) {
        SphereData data = dataVar.value<SphereData>();
        updateCadSpinboxes(data);
    }
    ui->cadqvtkWidget->update();
}

void MakeTool::updateSpinboxes(const SphereData& data) {
    ui->gpointXspin->blockSignals(true);
    ui->gpointYspin->blockSignals(true);
    ui->gpointZspin->blockSignals(true);
    ui->gpointwspin->blockSignals(true);
    ui->gpointxspin->blockSignals(true);
    ui->gpointyspin->blockSignals(true);
    ui->gpointzspin->blockSignals(true);

    ui->gpointXspin->setValue(data.X);
    ui->gpointYspin->setValue(data.Y);
    ui->gpointZspin->setValue(data.Z);
    ui->gpointwspin->setValue(data.w);
    ui->gpointxspin->setValue(data.x);
    ui->gpointyspin->setValue(data.y);
    ui->gpointzspin->setValue(data.z);

    ui->gpointXspin->blockSignals(false);
    ui->gpointYspin->blockSignals(false);
    ui->gpointZspin->blockSignals(false);
    ui->gpointwspin->blockSignals(false);
    ui->gpointxspin->blockSignals(false);
    ui->gpointyspin->blockSignals(false);
    ui->gpointzspin->blockSignals(false);
}

void MakeTool::updateCadSpinboxes(const SphereData& data) {
    ui->cadXSpin->blockSignals(true);
    ui->cadYSpin->blockSignals(true);
    ui->cadZSpin->blockSignals(true);
    ui->cadwSpin->blockSignals(true);
    ui->cadxSpin->blockSignals(true);
    ui->cadySpin->blockSignals(true);
    ui->cadzSpin->blockSignals(true);

    ui->cadXSpin->setValue(data.X);
    ui->cadYSpin->setValue(data.Y);
    ui->cadZSpin->setValue(data.Z);
    ui->cadwSpin->setValue(data.w);
    ui->cadxSpin->setValue(data.x);
    ui->cadySpin->setValue(data.y);
    ui->cadzSpin->setValue(data.z);

    ui->cadXSpin->blockSignals(false);
    ui->cadYSpin->blockSignals(false);
    ui->cadZSpin->blockSignals(false);
    ui->cadwSpin->blockSignals(false);
    ui->cadxSpin->blockSignals(false);
    ui->cadySpin->blockSignals(false);
    ui->cadzSpin->blockSignals(false);
}

void MakeTool::onDeleteActionTriggered()
{
    m_timer_1->stop();

    // 获取当前所有选中的 items
    QList<QListWidgetItem*> selectedItems = ui->graspListWidget->selectedItems();

    if (selectedItems.isEmpty()) {
        return;
    }

    QString confirmationText;
    if (selectedItems.size() == 1) {
        confirmationText = tr(u8"确认删除抓取点 '%1'?").arg(selectedItems.first()->text());
    }

    QMessageBox::StandardButton reply;
    reply = QMessageBox::question(this, tr(u8"确认 删除"),
        confirmationText,
        QMessageBox::Yes | QMessageBox::No);

    if (reply == QMessageBox::Yes) {
        for (auto item : selectedItems) {
            delete ui->graspListWidget->takeItem(ui->graspListWidget->row(item));
            renderer_grasp->RemoveActor(currentSelectedActor);
        }
    }
    ui->qvtkWidget->renderWindow()->Render();

    current_item = nullptr;
}

void MakeTool::onCustomContextMenuRequested(const QPoint& pos)
{

    QPoint globalPos = ui->graspListWidget->mapToGlobal(pos);

    if (ui->graspListWidget->selectedItems().isEmpty()) {
        return; // 直接返回，不显示菜单
    }

    QMenu contextMenu(tr("Context menu"), this);

    QAction deleteAction(tr("&Delete"), this);
    deleteAction.setShortcut(QKeySequence::Delete);

    connect(&deleteAction, &QAction::triggered, this, &MakeTool::onDeleteActionTriggered);

    contextMenu.addAction(&deleteAction);

    contextMenu.exec(globalPos);
}

void MakeTool::on_saveMultiGraspDataBtn_clicked() {

    if (!ui->graspListWidget) {
        return;
    }

    json jArray = json::array();
    int count = ui->graspListWidget->count();
    for (int i = 0; i < count; ++i) {
        QListWidgetItem* item = ui->graspListWidget->item(i);

        if (!item) continue;

        QVariant dataVar = item->data(GRASP_DATA_ROLE);
        SphereData data;
        const QVariantList list = dataVar.toList();
        if (list.size() == 7) {
            data.X = list.at(0).toDouble();
            data.Y = list.at(1).toDouble();
            data.Z = list.at(2).toDouble();
            data.w = list.at(3).toDouble();
            data.x = list.at(4).toDouble();
            data.y = list.at(5).toDouble();
            data.z = list.at(6).toDouble();
        }
        else if (dataVar.canConvert<SphereData>()) {
            data = dataVar.value<SphereData>();
        }
        else {
            continue;
        }
        jArray.push_back(data);
    }

    QString filename = QString("multiGrasp_") + QDateTime::currentDateTime().toString("yyyy-MM-dd-hh-mm-ss");

    QString filepath = QFileDialog::getSaveFileName(this, tr("Save multiGrasp"), QDir("./config/toolkit/").filePath(filename), "JSON(*.json)");
    if (filepath.isEmpty()) return;

    // 偏移位置
    nlohmann::json j;
    j["multiGrasp"] = jArray;

    //手眼标定
    Eigen::Quaterniond quaternion = mu->matrixToQuaternion(Flange2Cam.linear());
    std::vector<double> flange2cam = { Flange2Cam.translation().x(), Flange2Cam.translation().y(), Flange2Cam.translation().z(), quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z() };
    j["Flange2Cam"] = flange2cam;

    // 拍照位法兰位置
    quaternion = mu->matrixToQuaternion(CapBase2Flange.linear());
    std::vector<double> capflange = { CapBase2Flange.translation().x(), CapBase2Flange.translation().y(), CapBase2Flange.translation().z(),
        quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z() };
    j["capFlange"] = capflange;

    // 抓取位置
    quaternion = mu->matrixToQuaternion(GraspBase2Flange.linear());
    std::vector<double> graspflange = { GraspBase2Flange.translation().x(), GraspBase2Flange.translation().y(), GraspBase2Flange.translation().z(),
        quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z() };
    j["graspFlange"] = graspflange;

    // tcp位置
    quaternion = mu->matrixToQuaternion(Flange2Tcp.linear());
    std::vector<double> flange2tcp = { Flange2Tcp.translation().x(), Flange2Tcp.translation().y(), Flange2Tcp.translation().z(),
        quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z() };
    j["tcp"] = flange2tcp;

    j["calib"] = ui->calibEyeFilePath->text().toStdString();
    j["template"] = ui->pcdPathEdit->text().toStdString();
    j["handeye"] = ui->handEyeComb->currentIndex();

    j["classPath"] = ui->classEdit->text().toStdString();

    json jArray_cap = json::array();
    const int rows = ui->classTable->rowCount();
    for (int row = 0; row < rows; ++row) {
        QTableWidgetItem* item = ui->classTable->item(row, 2);
        if (!item) continue;

        const QStringList parts = item->text().split(',');
        if (parts.size() != 7) continue;

        bool ok = true;
        double v[7] = {};
        for (int i = 0; i < 7; ++i) {
            v[i] = parts.at(i).trimmed().toDouble(&ok);
            if (!ok) break;
        }
        if (!ok) continue;

        SphereData data(v[0], v[1], v[2], v[6], v[3], v[4], v[5]);
        jArray_cap.push_back(data);
    }
    j["classCapPose"] = jArray_cap;

    json jArray_grasp = json::array();
    for (int row = 0; row < rows; ++row) {
        QTableWidgetItem* item = ui->classTable->item(row, 3);
        if (!item) continue;

        const QStringList parts = item->text().split(',');
        if (parts.size() != 7) continue;

        bool ok = true;
        double v[7] = {};
        for (int i = 0; i < 7; ++i) {
            v[i] = parts.at(i).trimmed().toDouble(&ok);
            if (!ok) break;
        }
        if (!ok) continue;

        SphereData data(v[0], v[1], v[2], v[6], v[3], v[4], v[5]);
        jArray_grasp.push_back(data);
    }
    j["classGraspPose"] = jArray_grasp;

    std::ofstream file(filepath.toStdString());
    if (!file.is_open()) {
        printE(tr("Data (%1) save failed!").arg(filepath));
        return;
    }
    printI(tr("Data (%1) save done!").arg(filepath));
    file << j.dump(4);
    file.close();

    return;
}

void MakeTool::loadVisionConfig(const std::string& toolkit_path) {
    std::ifstream file(toolkit_path);
    if (!file.is_open()) {
        return;
    }

    json json_data;
    try {
        file >> json_data;
        utils::MultiGraspConfig vc = json_data.get<utils::MultiGraspConfig>();

        ui->quatcapBtn->clicked();
        ui->quatcapBtn->setChecked(true);
        ui->capXspin->setValue(vc.capFlange[0]);
        ui->capYspin->setValue(vc.capFlange[1]);
        ui->capZspin->setValue(vc.capFlange[2]);
        ui->capwspin->setValue(vc.capFlange[3]);
        ui->capxspin->setValue(vc.capFlange[4]);
        ui->capyspin->setValue(vc.capFlange[5]);
        ui->capzspin->setValue(vc.capFlange[6]);

        ui->quatTcpBtn->clicked();
        ui->quatTcpBtn->setChecked(true);
        ui->tcpXspin->setValue(vc.tcp[0]);
        ui->tcpYspin->setValue(vc.tcp[1]);
        ui->tcpZspin->setValue(vc.tcp[2]);
        ui->tcpwspin->setValue(vc.tcp[3]);
        ui->tcpxspin->setValue(vc.tcp[4]);
        ui->tcpyspin->setValue(vc.tcp[5]);
        ui->tcpzspin->setValue(vc.tcp[6]);

        ui->gQuatBtn->clicked();
        ui->gQuatBtn->setChecked(true);
        ui->gXSpin->setValue(vc.graspFlange[0]);
        ui->gYSpin->setValue(vc.graspFlange[1]);
        ui->gZSpin->setValue(vc.graspFlange[2]);
        ui->gquatwspin->setValue(vc.graspFlange[3]);
        ui->gquatxspin->setValue(vc.graspFlange[4]);
        ui->gquatyspin->setValue(vc.graspFlange[5]);
        ui->gquatzspin->setValue(vc.graspFlange[6]);

        ui->calibEyeFilePath->setText(QString::fromStdString(vc.calib_path));
        ui->pcdPathEdit->setText(QString::fromStdString(vc.template_pcd_path));

        ui->NotExistTcpBtn->clicked();
        ui->NotExistTcpBtn->setChecked(true);

        initClassTable(QString::fromStdString(vc.class_path));

        QTableWidget* table = ui->classTable;
        const bool blocked = table->blockSignals(true);
        const int rows = table->rowCount();
        for (int row = 0; row < rows; ++row) {
            QString s;
            if (row < static_cast<int>(vc.classCapPose.size())) {
                const utils::GraspPose& pose = vc.classCapPose[row];
                const bool empty = pose.X == 0 && pose.Y == 0 && pose.Z == 0
                    && pose.w == 0 && pose.x == 0 && pose.y == 0 && pose.z == 0;
                if (!empty) {
                    const double arr[7] = {
                        pose.X, pose.Y, pose.Z,
                        pose.x, pose.y, pose.z, pose.w
                    };
                    for (int i = 0; i < 7; ++i) {
                        if (i > 0) s += ',';
                        s += QString::number(arr[i], 'f', 3);
                    }
                }
            }
            QTableWidgetItem* item = table->item(row, 2);
            if (!item) {
                item = makeCell(QString(), Qt::AlignLeft | Qt::AlignVCenter);
                table->setItem(row, 2, item);
            }
            item->setText(s);
            item->setToolTip(s);
        }

        for (int row = 0; row < rows; ++row) {
            QString s;
            if (row < static_cast<int>(vc.classGraspPose.size())) {
                const utils::GraspPose& pose = vc.classGraspPose[row];
                const bool empty = pose.X == 0 && pose.Y == 0 && pose.Z == 0
                    && pose.w == 0 && pose.x == 0 && pose.y == 0 && pose.z == 0;
                if (!empty) {
                    const double arr[7] = {
                        pose.X, pose.Y, pose.Z,
                        pose.x, pose.y, pose.z, pose.w
                    };
                    for (int i = 0; i < 7; ++i) {
                        if (i > 0) s += ',';
                        s += QString::number(arr[i], 'f', 3);
                    }
                }
            }
            QTableWidgetItem* item = table->item(row, 3);
            if (!item) {
                item = makeCell(QString(), Qt::AlignLeft | Qt::AlignVCenter);
                table->setItem(row, 2, item);
            }
            item->setText(s);
            item->setToolTip(s);
        }

        table->blockSignals(blocked);


        ui->handEyeComb->setCurrentIndex(static_cast<int>(vc.handEyeSetting));

        if (pcl::io::loadPLYFile<pcl::PointXYZRGBNormal>(vc.template_pcd_path, *tool_cloud) == -1) {
            printE("Load Pcd Failed!");
            return;
        }

        max_count = 0;
        ui->graspListWidget->clear();
        for (auto pose : vc.multiGrasp) {
            SphereData data;
            data.X = pose.X;
            data.Y = pose.Y;
            data.Z = pose.Z;
            data.w = pose.w;
            data.x = pose.x;
            data.y = pose.y;
            data.z = pose.z;
            autoAddGraspPoint(data);
        }
    }
    catch (const std::exception& e) {
        file.close();
        return;
    }
    file.close();

    return;
}

void MakeTool::showPcd(const ct::Cloud::Ptr& cloud_in, const pcl::PolygonMesh mesh_in, const std::vector<HoleInfo>& holeInfo, int coorSize) {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_out(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::copyPointCloud(*cloud_in, *cloud_out);

    m_viewer->removeAllCoordinateSystems();
    m_viewer->removeAllPointClouds();
    m_viewer->removeAllShapes();
    m_viewer->addPointCloud(cloud_out, "cloud");

    if (ui->showMeshCheck->isChecked() && !mesh_in.polygons.empty()) {
        m_viewer->addPolygonMesh(mesh_in, "mesh");
    }

    // m_viewer->setPointCloudRenderingProperties( pcl::visualization::PCL_VISUALIZER_COLOR, 0, 0.2, 0.2, "mesh");

    m_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0, 1, 0, "cloud");
    m_viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "cloud");
    m_viewer->resetCamera();

    for (std::size_t i = 0; i < holeInfo.size(); ++i) {
        const HoleInfo& h = holeInfo[i];
        std::string id = "coord_" + std::to_string(i + 1);
        m_viewer->addCoordinateSystem(
            50,
            h.position.X(),   // x
            h.position.Y(),   // y
            h.position.Z() + ui->ignoreHoleDepthCheck->isChecked() ? 0.0 : h.depth_mm,   // z
            id);
    }

    // 点云已经加进 renderer。按钮槽里直接 Render 会在无效 FBO 上崩溃，交给 Qt 绘制。
    ui->cadqvtkWidget->update();
}

/*CAD model process*/
void MakeTool::on_handExecBtn_clicked() {

    std::string step_path = ui->cadModelPathEdit->text().toStdString();
    double diameter = ui->holeDiamSpin->value();
    double tolerance = 0.1;
    double height = ui->holeHeightSpin->value();
    if (step_path.empty() || diameter <= 0.0) {
        printE("Input Cad para is wrong!");
        return;
    }

    // 重新执行前，清掉 CAD 视图里上一次生成的网格、点云和抓取点 actor。
    m_timer_2->stop();

    for (int i = 0; i < ui->cadGraspListWidget->count(); ++i) {
        if (ui->cadGraspListWidget->item(i) == current_item) {
            current_item = nullptr;
            break;
        }
    }

    if (currentSelectedActor && renderer_cad_grasp->HasViewProp(currentSelectedActor)) {
        currentSelectedActor = nullptr;
        transformCallback_multi->SetClientData(nullptr);
    }
    renderer_cad_grasp->RemoveObserver(transformCallback_multi);

    std::vector<vtkActor*> previousCadActors;
    for (int i = 0; i < ui->cadGraspListWidget->count(); ++i) {
        QListWidgetItem* item = ui->cadGraspListWidget->item(i);
        if (!item) {
            continue;
        }
        const QVariant actorVar = item->data(ACTOR_POINTER_ROLE);
        if (actorVar.isNull()) {
            continue;
        }
        if (auto* actor = static_cast<vtkActor*>(actorVar.value<void*>())) {
            previousCadActors.push_back(actor);
        }
    }
    for (const auto& actor : allActors) {
        if (actor && renderer_cad_grasp->HasViewProp(actor.GetPointer())) {
            previousCadActors.push_back(actor.GetPointer());
        }
    }

    renderer_cad_grasp->RemoveAllViewProps();
    ui->cadGraspListWidget->clear();

    for (auto it = allActors.begin(); it != allActors.end(); ) {
        vtkActor* raw = it->GetPointer();
        bool remove = false;
        for (vtkActor* previous : previousCadActors) {
            if (previous == raw) {
                remove = true;
                break;
            }
        }
        if (remove) {
            it = allActors.erase(it);
        }
        else {
            ++it;
        }
    }

    if (m_viewer) {
        m_viewer->removeAllCoordinateSystems();
        m_viewer->removeAllPointClouds();
        m_viewer->removeAllShapes();
    }

    if (cad_cloud) {
        cad_cloud->clear();
    }
    if (post_cloud) {
        post_cloud->clear();
    }
    holes.clear();
    m_mesh = pcl::PolygonMesh();

    // 不要在按钮槽里直接 Render。控件可能还在隐藏页，上下文也不是当前上下文，
    // 这里 Render 会绑到无效 FBO 上崩溃。update 只登记一次重绘，由 Qt 在可绘制时执行。
    ui->cadqvtkWidget->update();

    ct::TicToc ticToc;
    ticToc.tic();

    CylindricalHoleDetector detector(step_path, diameter, tolerance);
    detector.setMeshDeflection(1.0);
    detector.setSampleCount(ui->samplePointNumSpin->value());
    if (!detector.process()) {
        printE("Cad Model analysis failed!");
        return;
    }
    float time_use = ticToc.toc();

    printI(tr("CAD model analysis and sampling done, take time %1 ms.").arg(time_use));

    cad_cloud = detector.pointCloud();
    holes = detector.holes();
    m_mesh = detector.polyMesh();

    initMesh(m_mesh, cadMeshActor);
    cadMeshActor->SetPickable(0);

    for (auto hole_dire : holes) {
        SphereData data;
        data.X = hole_dire.position.X();
        data.Y = hole_dire.position.Y();
        data.Z = hole_dire.position.Z();
        Eigen::Quaterniond q = dirToQuat(hole_dire.direction);
        data.w = q.w();
        data.x = q.x();
        data.y = q.y();
        data.z = q.z();
        autoCadAddGraspPoint(data);
    }

    // if(!cad_cloud->empty() && holes.size() > 0) this->showPcd(cad_cloud, m_mesh, holes, ui->coordinateSizeSpin->value());
}

void MakeTool::on_loadCadModelBtn_clicked() {
    QString filepath = QFileDialog::getOpenFileName(this, tr("Get CAD Model"), "", "CAD (*.step | *.stp)");
    if (filepath.isEmpty()) {
        printE("Load CAD Model Path File Failed!");
        return;
    }
    ui->cadModelPathEdit->setText(filepath);
    return;
}

void MakeTool::on_pcdProcessBtn_clicked() {
    if (cad_cloud->empty() || holes.size() < 1) return;
    Eigen::Vector4f min_pt, max_pt;
    pcl::getMinMax3D(*cad_cloud, min_pt, max_pt);
    const double diameter = (max_pt.head<3>() - min_pt.head<3>()).norm();
    const Eigen::Vector3d camera(0.0, 0.0, diameter);
    const double radius = diameter * 100.0;

    ct::TicToc ticToc;
    ticToc.tic();

    const auto result = pcl_utils::HiddenPointRemoval<pcl::PointXYZRGBNormal>(cad_cloud, camera, radius);
    const auto visible = pcl_utils::ExtractVisiblePoints<pcl::PointXYZRGBNormal>(cad_cloud, result.visible_indices);

    float time_use = ticToc.toc();

    printI(tr("PCD hidden point removal done, left point num is %1, take time %2 ms.").arg(visible->size()).arg(time_use));

    pcl::copyPointCloud(*visible, *post_cloud);

    if (!post_cloud->empty()) this->showPcd(post_cloud, m_mesh, holes, ui->coordinateSizeSpin->value());
}

void MakeTool::on_paraSaveBtn_clicked() {

}

Eigen::Quaterniond MakeTool::dirToQuat(const gp_Dir& direction)
{
    const Eigen::Vector3d from_z(0.0, 0.0, 1.0);  // 局部默认轴
    const Eigen::Vector3d to_dir(direction.X(), direction.Y(), direction.Z());
    Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(from_z, to_dir);
    if (q.norm() < 1e-12) {
        q = Eigen::Quaterniond::Identity();
    }
    else {
        q.normalize();
    }
    return q;  // (w, x, y, z)
}

void MakeTool::on_loadCadTcpBtn_clicked() {
    QString filepath = QFileDialog::getOpenFileName(this, tr("Get HandEye CalibFile"), "./config/tcp/", "Json (*.json)");
    if (filepath.isEmpty()) {
        printE("Load Tcp calibration json file failed!");
        return;
    }

    ui->cadTcpFileEdit->setText(filepath);
}

Eigen::Affine3d MakeTool::readQuatPoseFromJson(const std::string& filepath) {
    try
    {
        std::ifstream file(filepath);
        if (!file.is_open()) {
            printE("file open failed!");
            return Eigen::Affine3d::Identity();
        }

        json jsonData;
        file >> jsonData;
        file.close();

        std::vector<double> quaternion = jsonData["Quaternion"].get<std::vector<double>>();
        std::vector<double> translation = jsonData["Translation"].get<std::vector<double>>();

        Eigen::Quaterniond eigen_quat(
            quaternion[0],
            quaternion[1],
            quaternion[2],
            quaternion[3]
        );
        Eigen::Vector3d eigen_translation(
            translation[0],
            translation[1],
            translation[2]
        );

        Eigen::Affine3d transform_tcp = Eigen::Affine3d::Identity();
        transform_tcp.linear() = eigen_quat.toRotationMatrix();
        transform_tcp.translation() = eigen_translation;

        return transform_tcp;
    }
    catch (const std::exception&)
    {
        printE("file parser failed!");
        return Eigen::Affine3d::Identity();
    }
}

void MakeTool::applyTableStyle()
{
    QTableWidget* table = ui->classTable;
    table->setColumnCount(4);
    table->setHorizontalHeaderLabels(QStringList()
        << QStringLiteral("序号")
        << QStringLiteral("类别")
        << QStringLiteral("拍照点位姿")
        << QStringLiteral("抓取点位姿"));
    table->verticalHeader()->setVisible(false);
    table->verticalHeader()->setSectionResizeMode(QHeaderView::Fixed);
    table->verticalHeader()->setDefaultSectionSize(28);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setShowGrid(false);
    table->setWordWrap(false);
    table->setTextElideMode(Qt::ElideMiddle);
    table->setAlternatingRowColors(true);
    table->setCornerButtonEnabled(false);
    table->setFocusPolicy(Qt::StrongFocus);
    table->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    table->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);

    QPalette tablePalette = table->palette();
    tablePalette.setColor(QPalette::Base, QColor(0xff, 0xff, 0xff));
    tablePalette.setColor(QPalette::AlternateBase, QColor(0xf8, 0xfa, 0xfc));
    tablePalette.setColor(QPalette::Highlight, QColor(0xdb, 0xea, 0xfe));
    tablePalette.setColor(QPalette::HighlightedText, QColor(0x1e, 0x29, 0x3b));
    tablePalette.setColor(QPalette::Text, QColor(0x1e, 0x29, 0x3b));
    table->setPalette(tablePalette);

    QFont font;
#if QT_VERSION >= QT_VERSION_CHECK(5, 13, 0)
    font.setFamilies(QStringList()
        << QStringLiteral("Microsoft YaHei")
        << QStringLiteral("微软雅黑")
        << QStringLiteral("WenQuanYi Micro Hei")
        << QStringLiteral("Noto Sans CJK SC")
        << QStringLiteral("Droid Sans Fallback"));
#else
    font.setFamily(QStringLiteral("Microsoft YaHei"));
#endif
    font.setPixelSize(13);
    font.setBold(false);
    table->setFont(font);
    table->horizontalHeader()->setFont(font);

    QHeaderView* header = table->horizontalHeader();
    header->setHighlightSections(false);
    header->setSectionsClickable(false);
    header->setStretchLastSection(false);
    header->setMinimumSectionSize(56);
    header->setDefaultAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    header->setSectionResizeMode(QHeaderView::Interactive);
    header->setSectionResizeMode(0, QHeaderView::Fixed);
    header->setFixedHeight(32);
    table->setColumnWidth(0, 60);
    table->setColumnWidth(1, 96);
    table->setColumnWidth(2, 280);
    table->setColumnWidth(3, 280);

    table->setStyleSheet(QStringLiteral(
        "QTableWidget {"
        "  background-color: #ffffff;"
        "  alternate-background-color: #f8fafc;"
        "  border: 1px solid #e6ebf2;"
        "  selection-background-color: #dbeafe;"
        "  selection-color: #1e293b;"
        "  outline: none;"
        "}"
        "QTableWidget::item {"
        "  padding: 0px 8px;"
        "  border: none;"
        "  border-bottom: 1px solid #eef2f6;"
        "  color: #1e293b;"
        "}"
        "QTableWidget::item:selected,"
        "QTableWidget::item:selected:active,"
        "QTableWidget::item:selected:!active {"
        "  background-color: #dbeafe;"
        "  color: #1e293b;"
        "}"
        "QHeaderView::section {"
        "  background-color: #eef2f7;"
        "  color: #334155;"
        "  padding: 0px 8px;"
        "  border: none;"
        "  border-bottom: 1px solid #e6ebf2;"
        "  border-right: 1px solid #eef2f6;"
        "  font-weight: 400;"
        "}"));
}

void MakeTool::on_loadClassBtn_clicked()
{
    const QString path = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("选择文件"),
        "./config/",
        QStringLiteral("文本文件 (*.txt);;所有文件 (*.*)"));
    if (path.isEmpty())
        return;

    initClassTable(path);
}

void MakeTool::initClassTable(const QString& class_path) {
    QFile file(class_path);
    if (!file.open(QIODevice::ReadOnly)) {
        printE("Failed to open class text file: " + class_path);
        return;
    }

    ui->classEdit->setText(class_path);

    const QByteArray raw = file.readAll();
    file.close();

    const QStringList classes = classNamesFromText(decodeClassFile(raw));
    QTableWidget* table = ui->classTable;
    table->clearContents();
    table->setRowCount(classes.size());

    for (int i = 0; i < classes.size(); ++i) {
        table->setItem(i, 0, makeCell(QString::number(i + 1), Qt::AlignCenter));
        table->setItem(i, 1, makeCell(classes.at(i), Qt::AlignLeft | Qt::AlignVCenter));
        table->setItem(i, 2, makeCell(QString(), Qt::AlignLeft | Qt::AlignVCenter));
        table->setItem(i, 3, makeCell(QString(), Qt::AlignLeft | Qt::AlignVCenter));
    }

    if (table->rowCount() > 0)
        table->selectRow(0);
    else
        table->clearSelection();
}

void MakeTool::on_clearGraspBtn_clicked()
{
    const int row = ui->classTable->currentRow();
    if (row < 0) {
        printW(tr("Please select a row first!"));
        return;
    }

    if (QTableWidgetItem* item = ui->classTable->item(row, 2)) {
        item->setText(QString());
        item->setToolTip(QString());
    }
}

void MakeTool::on_recordGraspBtn_clicked() {
    const int row = ui->classTable->currentRow();
    if (row < 0) {
        printW(tr("Please select a row first!"));
        return;
    }

    Eigen::Affine3d transform_cap2flange = GetCapBase2FlangeMatrix();
    Eigen::Vector3d t_cap = transform_cap2flange.translation();
    Eigen::Quaterniond q_cap(transform_cap2flange.linear());
    q_cap.normalize();
    double arr_cap[7] = { t_cap.x(), t_cap.y(), t_cap.z(), q_cap.x(), q_cap.y(), q_cap.z(), q_cap.w() };
    QString s_cap2flange;
    for (int i = 0; i < 7; ++i) {
        if (i > 0) s_cap2flange += ',';
        s_cap2flange += QString::number(arr_cap[i], 'f', 3);  // 保留双精度有效位数
    }
    QTableWidgetItem* item_cap = ui->classTable->item(row, 2);
    if (!item_cap) {
        item_cap = makeCell(QString(), Qt::AlignLeft | Qt::AlignVCenter);
        ui->classTable->setItem(row, 2, item_cap);
    }
    item_cap->setText(s_cap2flange);
    item_cap->setToolTip(s_cap2flange);


    Eigen::Affine3d transform_grasp = GetGraspBase2FlangeMatrix();
    Eigen::Vector3d t = transform_grasp.translation();
    Eigen::Quaterniond q(transform_grasp.linear());
    q.normalize();
    double arr_grasp[7] = { t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w() };
    QString s;
    for (int i = 0; i < 7; ++i) {
        if (i > 0) s += ',';
        s += QString::number(arr_grasp[i], 'f', 3);  // 保留双精度有效位数
    }
    QTableWidgetItem* item_grasp = ui->classTable->item(row, 3);
    if (!item_grasp) {
        item_grasp = makeCell(QString(), Qt::AlignLeft | Qt::AlignVCenter);
        ui->classTable->setItem(row, 3, item_grasp);
    }
    item_grasp->setText(s);
    item_grasp->setToolTip(s);
}

