#include "KartWindow.h"

#include <QApplication>
#include <QComboBox>
#include <QDockWidget>
#include <QFileInfo>
#include <QHeaderView>
#include <QImage>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QSettings>
#include <QStatusBar>
#include <QTextBrowser>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QVTKOpenGLNativeWidget.h>

#include <algorithm>
#include <cmath>

#include <vtkActor.h>
#include <vtkActor2D.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkCameraPass.h>
#include <vtkCellPicker.h>
#include <vtkFloatArray.h>
#include <vtkImageData.h>
#include <vtkInformation.h>
#include <vtkRenderPassCollection.h>
#include <vtkSequencePass.h>
#include <vtkShadowMapBakerPass.h>
#include <vtkShadowMapPass.h>
#include <vtkSkybox.h>
#include <vtkTexture.h>
#include <vtkToneMappingPass.h>
#include <vtkTranslucentPass.h>
#include <vtkOverlayPass.h>
#include <vtkConeSource.h>
#include <vtkDataSetMapper.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkInteractorStyleUser.h>
#include <vtkLight.h>
#include <vtkLookupTable.h>
#include <vtkNew.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkPolyDataMapper2D.h>
#include <vtkProperty.h>
#include <vtkProperty2D.h>
#include <vtkRegularPolygonSource.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkTextActor.h>
#include <vtkTextProperty.h>
#include <vtkTransform.h>
#include <vtkUnsignedCharArray.h>
#include <vtkUnstructuredGrid.h>

#include "core/Kart.h"
#include "core/Palette.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kStep = 1.0 / 120.0;
constexpr int kAiPid[3] = { 21, 22, 23 };
constexpr int kKeyBoost = 0x01100001;   // left Ctrl
constexpr int kKeyDrift = 0x01100002;   // left Shift

QString ko(const char* s) { return QString::fromUtf8(s); }

// ---- procedural tiling textures (gray detail, multiplied with the palette colors)
double tileNoise(double u, double v, int cells, unsigned seed)
{
    auto hash = [&](int i, int j) {
        i = ((i % cells) + cells) % cells;
        j = ((j % cells) + cells) % cells;
        unsigned h = static_cast<unsigned>(i) * 374761393u + static_cast<unsigned>(j) * 668265263u + seed * 2246822519u;
        h = (h ^ (h >> 13)) * 1274126177u;
        return ((h ^ (h >> 16)) & 0xffffff) / 16777215.0;
    };
    const double x = u * cells, y = v * cells;
    const int i = static_cast<int>(std::floor(x)), j = static_cast<int>(std::floor(y));
    double fx = x - i, fy = y - j;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    const double a = hash(i, j), b = hash(i + 1, j), c = hash(i, j + 1), d = hash(i + 1, j + 1);
    return (a + (b - a) * fx) + ((c + (d - c) * fx) - (a + (b - a) * fx)) * fy;
}

double tileFbm(double u, double v, int base, int octaves, unsigned seed)
{
    double s = 0.0, amp = 0.5, norm = 0.0;
    for (int o = 0; o < octaves; ++o)
    {
        s += amp * tileNoise(u, v, base << o, seed + o * 17u);
        norm += amp;
        amp *= 0.5;
    }
    return s / norm;
}

template <class F>
vtkSmartPointer<vtkTexture> makeTexture(int n, F&& fn)
{
    vtkNew<vtkImageData> img;
    img->SetDimensions(n, n, 1);
    img->AllocateScalars(VTK_UNSIGNED_CHAR, 3);
    auto* p = static_cast<unsigned char*>(img->GetScalarPointer());
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i)
        {
            double c[3];
            fn((i + 0.5) / n, (j + 0.5) / n, c);
            for (int k = 0; k < 3; ++k)
                *p++ = static_cast<unsigned char>(std::clamp(c[k], 0.0, 1.0) * 255.0);
        }
    auto t = vtkSmartPointer<vtkTexture>::New();
    t->SetInputData(img);
    t->RepeatOn();
    t->InterpolateOn();
    t->MipmapOn();
    t->SetMaximumAnisotropicFiltering(16.0);
    return t;
}

template <class F>
void setTCoords(vtkDataSet* ds, F&& uv)
{
    vtkNew<vtkFloatArray> tc;
    tc->SetName("TCoords");
    tc->SetNumberOfComponents(2);
    tc->SetNumberOfTuples(ds->GetNumberOfPoints());
    for (vtkIdType i = 0; i < ds->GetNumberOfPoints(); ++i)
    {
        double p[3], t[2];
        ds->GetPoint(i, p);
        uv(p, t);
        tc->SetTuple(i, t);
    }
    ds->GetPointData()->SetTCoords(tc);
}

// sky for the skybox and the image based lighting (equirectangular): horizon haze -> deep blue,
// soft clouds, a warm ground color below the horizon (light bouncing off the grass)
vtkSmartPointer<vtkTexture> makeSky()
{
    const int W = 1024, H = 512;
    vtkNew<vtkImageData> img;
    img->SetDimensions(W, H, 1);
    img->AllocateScalars(VTK_UNSIGNED_CHAR, 3);
    auto* p = static_cast<unsigned char*>(img->GetScalarPointer());
    for (int j = 0; j < H; ++j)
        for (int i = 0; i < W; ++i)
        {
            const double v = (j + 0.5) / H, u = (i + 0.5) / W;
            const double e = (v - 0.5) * kPi;   // elevation
            double c[3];
            if (e >= 0.0)
            {
                const double t = std::pow(std::sin(e), 0.55);
                c[0] = 0.86 + (0.22 - 0.86) * t;
                c[1] = 0.93 + (0.50 - 0.93) * t;
                c[2] = 1.00 + (0.95 - 1.00) * t;
                const double cl = tileFbm(u * 3.0, v * 1.5, 4, 5, 7);
                const double amount = std::clamp((cl - 0.52) * 3.0, 0.0, 1.0) * std::clamp(e * 6.0, 0.0, 1.0) * (1.0 - t * 0.6);
                for (double& k : c)
                    k = k + (1.0 - k) * amount * 0.85;
            }
            else
            {
                const double t = std::min(1.0, -e * 3.0);
                c[0] = 0.80 + (0.42 - 0.80) * t;
                c[1] = 0.86 + (0.62 - 0.86) * t;
                c[2] = 0.86 + (0.32 - 0.86) * t;
            }
            for (double k : c)
                *p++ = static_cast<unsigned char>(std::clamp(k, 0.0, 1.0) * 255.0);
        }
    auto t = vtkSmartPointer<vtkTexture>::New();
    t->SetInputData(img);
    t->InterpolateOn();
    t->MipmapOn();
    t->UseSRGBColorSpaceOn();
    return t;
}

QString fmtTime(double t)
{
    if (t >= 1e8)
        return QStringLiteral("-:--.--");
    const int m = static_cast<int>(t / 60.0);
    return QString("%1:%2").arg(m).arg(t - 60.0 * m, 5, 'f', 2, QChar('0'));
}

vtkSmartPointer<vtkTextActor> makeText(double x, double y, int size, bool bold, int justify = 0)
{
    auto t = vtkSmartPointer<vtkTextActor>::New();
    t->GetPositionCoordinate()->SetCoordinateSystemToNormalizedViewport();
    t->SetPosition(x, y);
    vtkTextProperty* p = t->GetTextProperty();
    // a font with Hangul (the default VTK fonts have none)
    const char* font = bold ? "C:/Windows/Fonts/malgunbd.ttf" : "C:/Windows/Fonts/malgun.ttf";
    if (QFileInfo::exists(font))
    {
        p->SetFontFamily(VTK_FONT_FILE);
        p->SetFontFile(font);
    }
    p->SetFontSize(size);
    p->SetBold(bold);
    p->SetColor(1.0, 1.0, 1.0);
    p->SetShadow(true);
    p->SetShadowOffset(2, -2);
    if (justify == 1) p->SetJustificationToCentered();
    if (justify == 2) p->SetJustificationToRight();
    p->SetVerticalJustificationToTop();
    p->SetLineSpacing(1.45);
    return t;
}

const char* kHelp = u8R"(
<h2>🏁 Kart Racer 사용 안내</h2>
<p>마을 옆 경사로를 올라 고가 위를 도는 <b>오리지널 카트 서킷</b>(약 2.5 km)에서 AI 카트 3대와 3바퀴 레이스를 합니다.</p>
<h3>조작</h3>
<table>
<tr><td><b>숫자패드 8 / ↑</b></td><td>가속</td></tr>
<tr><td><b>숫자패드 5 / ↓</b></td><td>브레이크 · 후진</td></tr>
<tr><td><b>숫자패드 4 6 / ← →</b></td><td>핸들</td></tr>
<tr><td><b>왼쪽 Shift</b></td><td>드리프트: 방향키와 함께. <b>짧게 톡 = 숏 드리프트, 길게 = 풀 드리프트</b>.
Shift를 떼도 카트는 계속 미끄러집니다. 코너 방향키를 누르고 있으면 <b>끌기</b>(미끄러짐 유지),
반대 방향키로 잡으면 차체가 펴지며 끝납니다. 드리프트 중 <b>반대 방향 + Shift = 커팅</b>(반대쪽 드리프트로 전환),
같은 방향 + Shift = 다시 깊게. 드리프트 시작 직후 게이지가 가장 많이 찹니다</td></tr>
<tr><td><b>왼쪽 Ctrl</b></td><td>부스터 사용 (게이지가 가득 차면 1개, 최대 2개 보관)</td></tr>
<tr><td><b>순간 부스터</b></td><td>드리프트를 끝낸 직후(0.45초 안) 가속 키를 <b>뗐다가 다시</b> 누르면 짧은 가속 (파란 불꽃)</td></tr>
<tr><td><b>R</b></td><td>다시 시작</td></tr>
<tr><td><b>F2</b></td><td>입력 확인: 게임이 받은 키를 오른쪽 아래에 표시 (누른 키가 안 켜지면 키보드 동시입력 한계)</td></tr>
<tr><td><b>C</b></td><td>카메라 (추격 / 콕핏 / 위에서)</td></tr>
<tr><td><b>G</b></td><td>고스트 (내 최고 랩 재생) 켜기/끄기</td></tr>
<tr><td><b>마우스 클릭</b></td><td>부품 선택 (노란 테두리, 왼쪽 PID 목록과 연동)</td></tr>
</table>
<h3>코스</h3>
<ol>
<li>출발: 마을 큰길 → 오른쪽 끝 <b>헤어핀</b>(드리프트 구간), 출구에 <b>부스터 패드</b>(하늘색)</li>
<li><b>경사로</b>를 올라 고가도로로 → 출발 직선 위를 <b>다리</b>로 건넘 (높이 7.5 m)</li>
<li>마을 지붕 위를 크게 도는 <b>고가 커브</b> → 내리막</li>
<li>마을 뒷길 S자 → 결승선</li>
</ol>
<h3>물리</h3>
<ul>
<li>평소에는 타이어가 옆으로 약 1.8 g까지 버팁니다. 드리프트 중에는 옆 그립이 크게 줄어 뒤가 미끄러지고,
    차체는 코너 안쪽으로 계속 돌아갑니다 (핸들로 라인만 조절)</li>
<li>최고 속도 약 200 km/h, 부스터 2.85초 동안 약 300 km/h (주황 불꽃), 순간 부스터 0.9초 (파란 불꽃)</li>
<li>관성: 카트는 운동량을 유지합니다. 코너에서 살짝 밀려 나가고, 가속 키를 떼면 천천히 감속합니다</li>
<li>드리프트 중 <b>반대 방향(카운터)</b>을 누르면 회전이 멈추고 차체가 펴지며, 미끄러짐이 잡히면 드리프트가 끝납니다</li>
<li>오르막은 느려지고 내리막은 빨라집니다</li>
<li>벽에 닿으면 튕기며 감속, 카트끼리는 운동량을 주고받으며 밀칩니다</li>
</ul>
<h3>과제 요소 (VTK drive-vehicle 예제 기반)</h3>
<ul>
<li>모든 형상은 <b>육면체(hexahedron) 메시</b> + 셀마다 팔레트 색 (ElementScalar)</li>
<li><b>PID 액터</b>: 카트 1~4 (차체·드라이버·바퀴·전방 카메라), 트랙 5~11, AI 카트 21~23 — 왼쪽 목록에서 보이기/숨기기</li>
<li><b>피킹 하이라이트</b>: 클릭한 부품이 노란 와이어프레임으로 강조</li>
<li><b>전방 카메라</b>: 오른쪽 위 작은 화면 = 내 카트 앞 카메라(PID 4)에서 본 장면</li>
</ul>
)";
}

KartWindow::KartWindow(const DemoOptions& demo, QWidget* parent)
    : QMainWindow(parent), m_demo(demo), m_pids(std::make_unique<PidActorManager>())
{
    setWindowTitle(ko(u8"Kart Racer — 빌리지 서킷 (오리지널)"));
    resize(1500, 900);
    QSettings st("KartRacer", "KartRacer");
    m_bestEver = st.value("bestLap", 1e9).toDouble();

    setupUi();
    setupScene();
    setupFrontCamera();
    setupHud();
    setupMinimap();
    m_camera = std::clamp(demo.camera, 0, 2);
    m_cameraCombo->setCurrentIndex(m_camera);
    m_aiCombo->setCurrentIndex(std::clamp(demo.ai, 0, 3));
    restartRace();

    // physical keys (scan codes) via Windows Raw Input: no stuck keys from NumLock / Shift / IME
    m_raw = std::make_unique<RawKeyboard>();
    qApp->installNativeEventFilter(m_raw.get());
    m_raw->registerWindow(reinterpret_cast<void*>(winId()));

    m_timer = new QTimer(this);
    m_timer->setTimerType(Qt::PreciseTimer);
    connect(m_timer, &QTimer::timeout, this, &KartWindow::tick);
    m_timer->start(0);
    m_clock.start();
}

KartWindow::~KartWindow()
{
    if (m_raw)
        qApp->removeNativeEventFilter(m_raw.get());
}

// =====================================================================
// UI chrome
// =====================================================================
void KartWindow::setupUi()
{
    m_vtk = new QVTKOpenGLNativeWidget(this);
    m_vtk->setFocusPolicy(Qt::StrongFocus);
    m_vtk->installEventFilter(this);
    setCentralWidget(m_vtk);

    auto* bar = addToolBar(ko(u8"레이스"));
    bar->setMovable(false);
    QAction* restart = bar->addAction(ko(u8"🏁 다시 시작 (R)"));
    connect(restart, &QAction::triggered, this, &KartWindow::restartRace);
    bar->addSeparator();
    bar->addWidget(new QLabel(ko(u8" 카메라 "), this));
    m_cameraCombo = new QComboBox(this);
    m_cameraCombo->addItems({ ko(u8"추격"), ko(u8"콕핏"), ko(u8"위에서") });
    m_cameraCombo->setFocusPolicy(Qt::NoFocus);
    connect(m_cameraCombo, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int i) {
        m_camera = i;
        m_camInit = false;
        m_vtk->setFocus();
    });
    bar->addWidget(m_cameraCombo);
    bar->addWidget(new QLabel(ko(u8"  AI 카트 "), this));
    m_aiCombo = new QComboBox(this);
    m_aiCombo->addItems({ "0", "1", "2", "3" });
    m_aiCombo->setFocusPolicy(Qt::NoFocus);
    connect(m_aiCombo, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { restartRace(); });
    bar->addWidget(m_aiCombo);
    bar->addSeparator();
    m_ghostAction = bar->addAction(ko(u8"👻 고스트 (G)"));
    m_ghostAction->setCheckable(true);
    m_ghostAction->setChecked(true);
    m_frontCamAction = bar->addAction(ko(u8"📷 전방 카메라"));
    m_frontCamAction->setCheckable(true);
    m_frontCamAction->setChecked(true);
    connect(m_frontCamAction, &QAction::toggled, this, [this](bool on) {
        if (m_front) m_front->SetDraw(on);
        if (m_frontLabel) m_frontLabel->SetVisibility(on);
    });
    QAction* help = bar->addAction(ko(u8"❓ 도움말 (F1)"));
    help->setCheckable(true);

    // PID list (as in the example): check = visible, click = select
    auto* pidDock = new QDockWidget(ko(u8"PID / 부품"), this);
    m_tree = new QTreeWidget(pidDock);
    m_tree->setHeaderLabels({ ko(u8"체크 = 보이기, 클릭 = 선택") });
    m_tree->setFocusPolicy(Qt::NoFocus);
    pidDock->setWidget(m_tree);
    pidDock->setMinimumWidth(260);
    addDockWidget(Qt::LeftDockWidgetArea, pidDock);

    m_helpDock = new QDockWidget(ko(u8"사용 안내"), this);
    auto* browser = new QTextBrowser(m_helpDock);
    browser->setHtml(ko(kHelp));
    browser->setFocusPolicy(Qt::NoFocus);
    m_helpDock->setWidget(browser);
    m_helpDock->setMinimumWidth(320);
    addDockWidget(Qt::RightDockWidgetArea, m_helpDock);
    m_helpDock->hide();
    connect(help, &QAction::toggled, m_helpDock, &QDockWidget::setVisible);
    connect(m_helpDock, &QDockWidget::visibilityChanged, help, &QAction::setChecked);

    statusBar()->showMessage(ko(u8"숫자패드 8 가속 · 5 브레이크 · 4 6 핸들   왼쪽 Shift 드리프트   왼쪽 Ctrl 부스터   R 다시 시작   C 카메라"));
}

// =====================================================================
// scene
// =====================================================================
void KartWindow::setupScene()
{
    m_renderWindow = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    m_vtk->setRenderWindow(m_renderWindow);
    m_renderWindow->SetNumberOfLayers(2);
    m_renderer = vtkSmartPointer<vtkRenderer>::New();
    m_renderWindow->AddRenderer(m_renderer);
    vtkNew<vtkInteractorStyleUser> style;   // the camera is driven by the game, not by the mouse
    m_renderWindow->GetInteractor()->SetInteractorStyle(style);

    m_lut = vtkSmartPointer<vtkLookupTable>::New();
    m_lut->SetNumberOfTableValues(Palette::Count);
    m_lut->SetTableRange(-0.5, Palette::Count - 0.5);
    m_lut->Build();
    for (int i = 0; i < Palette::Count; ++i)
    {
        const double* c = Palette::color(i);
        m_lut->SetTableValue(i, c[0], c[1], c[2], 1.0);
    }

    // every PID grid: track scene + the player's kart parts + one mesh per AI kart
    auto grids = m_race.track.buildScene();
    const KartShapes::Parts player = KartShapes::build(Palette::KartRed);
    grids[1] = player.body;
    grids[2] = player.driver;
    grids[3] = player.wheels;
    grids[4] = player.camera;
    const int aiPaint[3] = { Palette::KartBlue, Palette::KartGreen, Palette::KartYellow };
    for (int k = 0; k < 3; ++k)
        grids[kAiPid[k]] = KartShapes::buildMerged(aiPaint[k]);

    // texture coordinates (world planar) for the surfaces that get a detail texture
    setTCoords(grids[Track::PidSurface], [](const double p[3], double t[2]) { t[0] = p[0] / 5.0; t[1] = p[1] / 5.0; });
    setTCoords(grids[Track::PidGround], [](const double p[3], double t[2]) { t[0] = p[0] / 7.0; t[1] = p[1] / 7.0; });
    for (int pid : { int(Track::PidBarriers), int(Track::PidViaduct), int(Track::PidHouses) })
        setTCoords(grids[pid], [](const double p[3], double t[2]) { t[0] = (p[0] + p[1]) / 3.0; t[1] = p[2] / 3.0; });
    setTCoords(grids[Track::PidTrees], [](const double p[3], double t[2]) { t[0] = (p[0] - p[1]) / 2.0; t[1] = p[2] / 2.0; });
    m_grids = grids;

    m_pids->setLookupTable(m_lut, -0.5, Palette::Count - 0.5);
    m_pids->setVehiclePredicate([](int pid) { return pid <= 4 || pid >= 21; });
    m_pids->buildFromPidGrids(m_renderer, grids);

    m_kartTransforms.clear();
    for (int k = 0; k < 4; ++k)
        m_kartTransforms.push_back(vtkSmartPointer<vtkTransform>::New());
    for (int pid = 1; pid <= 4; ++pid)
        m_pids->setUserTransform(pid, m_kartTransforms[0]);
    for (int k = 0; k < 3; ++k)
        m_pids->setUserTransform(kAiPid[k], m_kartTransforms[k + 1]);
    for (int pid : { 1, 21, 22, 23 })
        m_pids->setPbr(pid, true, 0.1, 0.32);   // glossy kart paint (reflects the sky)

    // detail textures: asphalt grain, grass blades, plaster / concrete, leaves
    auto asphalt = makeTexture(512, [](double u, double v, double c[3]) {
        const double fine = tileNoise(u, v, 256, 1), grain = tileNoise(u, v, 96, 2), blot = tileFbm(u, v, 4, 4, 3);
        double g = 0.94 + 0.10 * (grain - 0.5) + 0.14 * (fine - 0.5);
        if (fine > 0.94) g += 0.10;
        g -= 0.10 * std::max(0.0, blot - 0.6) / 0.4;
        c[0] = c[1] = c[2] = g;
    });
    auto grass = makeTexture(512, [](double u, double v, double c[3]) {
        const double clump = tileFbm(u, v, 6, 4, 21);
        const double blade = tileNoise(u, v, 256, 22) * 0.6 + tileNoise(u, v, 96, 23) * 0.4;
        const double g = 0.92 + 0.26 * (clump - 0.5) + 0.24 * (blade - 0.5);
        c[0] = g; c[1] = g + 0.03; c[2] = g - 0.06;
    });
    auto plaster = makeTexture(512, [](double u, double v, double c[3]) {
        const double n = tileFbm(u, v, 8, 5, 31);
        double g = 0.93 + 0.10 * (n - 0.5);
        if (std::fmod(v * 4.0, 1.0) < 0.04) g -= 0.07;   // board / tile lines
        c[0] = c[1] = c[2] = g;
    });
    auto leaves = makeTexture(256, [](double u, double v, double c[3]) {
        const double n = tileFbm(u, v, 16, 4, 41);
        const double g = 0.80 + 0.40 * (n - 0.5) + 0.15 * (tileNoise(u, v, 128, 42) - 0.5);
        c[0] = g - 0.05; c[1] = g + 0.04; c[2] = g - 0.08;
    });
    auto tex = [&](int pid, vtkTexture* t) {
        if (vtkActor* a = m_pids->getActorByPid(pid))
            a->SetTexture(t);
    };
    tex(Track::PidSurface, asphalt);
    tex(Track::PidGround, grass);
    tex(Track::PidBarriers, plaster);
    tex(Track::PidViaduct, plaster);
    tex(Track::PidHouses, plaster);
    tex(Track::PidTrees, leaves);
    // shadow map: who casts, who receives (the sky dome / clouds do neither -> the shadow map covers only
    // the circuit and stays sharp); a little ambient so the faces away from the sun are not black
    for (int pid : m_pids->getPidList())
    {
        vtkActor* a = m_pids->getActorByPid(pid);
        if (!a || pid == Track::PidSky)
            continue;
        a->GetProperty()->SetAmbient(0.28);
        a->GetProperty()->SetDiffuse(0.85);
    }
    if (vtkActor* sky = m_pids->getActorByPid(Track::PidSky))
    {
        sky->GetProperty()->SetAmbient(0.55);   // clouds glow, hills fade into the haze
        sky->GetProperty()->SetDiffuse(0.6);
        sky->PickableOff();
    }

    // blob shadows under the karts
    vtkNew<vtkRegularPolygonSource> disc;
    disc->SetNumberOfSides(28);
    disc->SetRadius(1.0);
    vtkNew<vtkPolyDataMapper> discMapper;
    discMapper->SetInputConnection(disc->GetOutputPort());
    for (int k = 0; k < 4; ++k)
    {
        auto t = vtkSmartPointer<vtkTransform>::New();
        m_shadowTransforms.push_back(t);
        vtkNew<vtkActor> a;
        a->SetMapper(discMapper);
        a->SetUserTransform(t);
        a->GetProperty()->SetColor(0.0, 0.0, 0.0);
        a->GetProperty()->SetOpacity(0.18);
        a->GetProperty()->LightingOff();
        a->PickableOff();
        m_renderer->AddActor(a);
    }

    // booster flames: two cones out of the exhausts of every kart (scaled / colored per frame)
    {
        vtkNew<vtkConeSource> cone;
        cone->SetResolution(14);
        cone->SetRadius(0.13);
        cone->SetHeight(1.0);
        cone->SetDirection(-1.0, 0.0, 0.0);
        cone->SetCenter(-0.5, 0.0, 0.0);   // base at the origin, tip toward -x (backward)
        vtkNew<vtkPolyDataMapper> cm;
        cm->SetInputConnection(cone->GetOutputPort());
        for (int k = 0; k < 4; ++k)
            for (int side = 0; side < 2; ++side)
            {
                auto t = vtkSmartPointer<vtkTransform>::New();
                auto a = vtkSmartPointer<vtkActor>::New();
                a->SetMapper(cm);
                a->SetUserTransform(t);
                a->GetProperty()->LightingOff();
                a->GetProperty()->SetOpacity(0.85);
                a->PickableOff();
                a->SetVisibility(false);
                m_renderer->AddActor(a);
                m_flames.push_back(a);
                m_flameTransforms.push_back(t);
            }
    }

    // ghost of the best lap: translucent cyan kart
    {
        vtkNew<vtkDataSetMapper> gm;
        gm->SetInputData(KartShapes::buildMerged(Palette::KartRed));
        gm->ScalarVisibilityOff();
        m_ghostTransform = vtkSmartPointer<vtkTransform>::New();
        m_ghostActor = vtkSmartPointer<vtkActor>::New();
        m_ghostActor->SetMapper(gm);
        m_ghostActor->SetUserTransform(m_ghostTransform);
        m_ghostActor->GetProperty()->SetColor(0.45, 0.9, 1.0);
        m_ghostActor->GetProperty()->SetOpacity(0.35);
        m_ghostActor->PickableOff();
        m_ghostActor->SetVisibility(false);
        m_renderer->AddActor(m_ghostActor);
    }

    // sunny afternoon: sun + soft fill, sky gradient
    m_renderer->RemoveAllLights();
    vtkNew<vtkLight> sun;
    sun->SetLightTypeToSceneLight();
    sun->SetPositional(false);
    sun->SetPosition(-240.0, -160.0, 380.0);
    sun->SetFocalPoint(0.0, 0.0, 0.0);
    sun->SetIntensity(1.15);
    sun->SetColor(1.0, 0.96, 0.88);
    m_renderer->AddLight(sun);
    vtkNew<vtkLight> fill;
    fill->SetLightTypeToHeadlight();
    fill->SetIntensity(0.35);
    m_renderer->AddLight(fill);
    m_renderer->SetTwoSidedLighting(true);
    m_renderer->GradientBackgroundOn();
    m_renderer->SetBackground(0.80, 0.88, 0.96);
    m_renderer->SetBackground2(0.30, 0.55, 0.90);
    m_renderer->UseFXAAOn();

    // sky dome + image based lighting (the glossy karts reflect it)
    {
        auto sky = makeSky();
        m_renderer->SetEnvironmentUp(0.0, 0.0, 1.0);
        m_renderer->SetEnvironmentRight(1.0, 0.0, 0.0);
        m_renderer->UseImageBasedLightingOn();
        m_renderer->SetEnvironmentTexture(sky, true);
        vtkNew<vtkSkybox> box;
        box->SetProjectionToSphere();
        box->SetTexture(sky);
        box->GammaCorrectOn();
        m_renderer->AddActor(box);
    }

    // real-time sun shadows (shadow map) + filmic tone mapping
    {
        vtkNew<vtkShadowMapPass> shadows;
        shadows->GetShadowMapBakerPass()->SetResolution(4096);
        vtkNew<vtkSequencePass> seq;
        vtkNew<vtkRenderPassCollection> passes;
        passes->AddItem(shadows->GetShadowMapBakerPass());
        passes->AddItem(shadows);
        vtkNew<vtkTranslucentPass> translucent;
        passes->AddItem(translucent);
        vtkNew<vtkOverlayPass> overlay;
        passes->AddItem(overlay);
        seq->SetPasses(passes);
        vtkNew<vtkCameraPass> cameraPass;
        cameraPass->SetDelegatePass(seq);
        vtkNew<vtkToneMappingPass> tone;
        tone->SetToneMappingType(vtkToneMappingPass::GenericFilmic);
        tone->SetGenericFilmicDefaultPresets();
        tone->SetExposure(1.05);
        tone->SetDelegatePass(cameraPass);
        m_renderer->SetPass(tone);
    }

    m_picker = vtkSmartPointer<vtkCellPicker>::New();
    m_picker->SetTolerance(0.0005);

    // PID tree
    m_tree->blockSignals(true);
    for (int pid : m_pids->getPidList())
    {
        auto* it = new QTreeWidgetItem(m_tree);
        it->setText(0, QString("PID %1  ").arg(pid) + ko(Track::pidNameKo(pid)));
        it->setData(0, Qt::UserRole, pid);
        it->setCheckState(0, Qt::Checked);
    }
    m_tree->blockSignals(false);
    connect(m_tree, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* it, int) {
        m_pids->setVisibility(it->data(0, Qt::UserRole).toInt(), it->checkState(0) == Qt::Checked);
    });
    connect(m_tree, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it, int) {
        selectPid(it->data(0, Qt::UserRole).toInt());
    });
}

void KartWindow::setupFrontCamera()
{
    // second renderer = the camera on the kart's nose (PID 4), sharing the meshes
    m_front = vtkSmartPointer<vtkRenderer>::New();
    m_front->SetViewport(0.735, 0.695, 0.995, 0.99);
    m_front->SetBackground(0.55, 0.72, 0.92);
    m_front->InteractiveOff();
    for (int pid : m_pids->getPidList())
    {
        if (pid <= 4)
            continue;   // its own kart is behind the lens
        vtkActor* src = m_pids->getActorByPid(pid);
        vtkNew<vtkActor> a;
        a->SetMapper(src->GetMapper());
        a->GetProperty()->DeepCopy(src->GetProperty());
        a->SetUserTransform(src->GetUserTransform());
        a->PickableOff();
        m_front->AddActor(a);
    }
    m_front->GetActiveCamera()->SetViewAngle(70.0);
    m_front->GradientBackgroundOn();
    m_front->SetBackground(0.86, 0.92, 1.0);
    m_front->SetBackground2(0.30, 0.55, 0.92);
    // same sun as the main view (a camera headlight alone leaves the road black at grazing angles)
    m_front->RemoveAllLights();
    vtkNew<vtkLight> sun;
    sun->SetLightTypeToSceneLight();
    sun->SetPosition(-300.0, -200.0, 400.0);
    sun->SetFocalPoint(0.0, 0.0, 0.0);
    sun->SetIntensity(0.95);
    m_front->AddLight(sun);
    vtkNew<vtkLight> fill;
    fill->SetLightTypeToHeadlight();
    fill->SetIntensity(0.35);
    m_front->AddLight(fill);
    m_renderWindow->AddRenderer(m_front);
}

// =====================================================================
// HUD
// =====================================================================
void KartWindow::setupHud()
{
    m_hud = vtkSmartPointer<vtkRenderer>::New();
    m_hud->SetLayer(1);
    m_hud->PreserveColorBufferOn();
    m_hud->InteractiveOff();
    m_renderWindow->AddRenderer(m_hud);

    m_lapText = makeText(0.015, 0.975, 34, true);
    m_timeText = makeText(0.015, 0.89, 17, false);
    m_placeText = makeText(0.985, 0.66, 56, true, 2);
    m_speedText = makeText(0.5, 0.155, 40, true, 1);
    m_centerText = makeText(0.5, 0.66, 110, true, 1);
    m_centerText->GetTextProperty()->SetColor(1.0, 0.85, 0.15);
    m_msgText = makeText(0.5, 0.86, 30, true, 1);
    m_msgText->GetTextProperty()->SetColor(0.55, 0.95, 1.0);
    m_resultText = makeText(0.5, 0.56, 22, true, 1);
    m_resultText->GetTextProperty()->SetBackgroundColor(0.02, 0.04, 0.08);
    m_resultText->GetTextProperty()->SetBackgroundOpacity(0.72);
    m_frontLabel = makeText(0.74, 0.985, 12, true);
    m_frontLabel->SetInput(u8"전방 카메라 (PID 4)");
    m_driftText = makeText(0.5, 0.215, 22, true, 1);
    m_keysText = makeText(0.985, 0.12, 18, true, 2);
    m_keysText->GetTextProperty()->SetBackgroundColor(0.02, 0.04, 0.08);
    m_keysText->GetTextProperty()->SetBackgroundOpacity(0.6);
    m_hud->AddActor2D(m_keysText);
    for (auto* t : { m_lapText.Get(), m_timeText.Get(), m_placeText.Get(), m_speedText.Get(), m_centerText.Get(),
                     m_msgText.Get(), m_resultText.Get(), m_frontLabel.Get(), m_driftText.Get() })
        m_hud->AddActor2D(t);

    // boost gauge + stored boosts (rebuilt every frame in pixels)
    m_gaugePoly = vtkSmartPointer<vtkPolyData>::New();
    vtkNew<vtkPolyDataMapper2D> gm;
    gm->SetInputData(m_gaugePoly);
    gm->SetColorModeToDirectScalars();
    m_gaugeActor = vtkSmartPointer<vtkActor2D>::New();
    m_gaugeActor->SetMapper(gm);
    m_hud->AddActor2D(m_gaugeActor);
}

void KartWindow::setupMinimap()
{
    m_minimapTrack = vtkSmartPointer<vtkPolyData>::New();
    vtkNew<vtkPolyDataMapper2D> tm;
    tm->SetInputData(m_minimapTrack);
    tm->SetColorModeToDirectScalars();
    m_minimapActor = vtkSmartPointer<vtkActor2D>::New();
    m_minimapActor->SetMapper(tm);
    m_minimapActor->GetProperty()->SetLineWidth(4.0);
    m_hud->AddActor2D(m_minimapActor);

    m_minimapDots = vtkSmartPointer<vtkPolyData>::New();
    vtkNew<vtkPolyDataMapper2D> dm;
    dm->SetInputData(m_minimapDots);
    dm->SetColorModeToDirectScalars();
    m_minimapDotsActor = vtkSmartPointer<vtkActor2D>::New();
    m_minimapDotsActor->SetMapper(dm);
    m_hud->AddActor2D(m_minimapDotsActor);
}

// =====================================================================
// race control
// =====================================================================
void KartWindow::restartRace()
{
    const int ai = m_aiCombo ? m_aiCombo->currentIndex() : 3;
    m_race.reset(ai);
    m_race.playerAuto = m_demo.autoDrive;
    for (int k = 0; k < 3; ++k)
    {
        const bool on = k < ai;
        m_pids->setVisibility(kAiPid[k], on);
        for (int i = 0; i < m_tree->topLevelItemCount(); ++i)
        {
            QTreeWidgetItem* it = m_tree->topLevelItem(i);
            if (it->data(0, Qt::UserRole).toInt() == kAiPid[k])
            {
                m_tree->blockSignals(true);
                it->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
                m_tree->blockSignals(false);
            }
        }
    }
    m_camInit = false;
    m_accum = 0.0;
    if (m_vtk)
        m_vtk->setFocus();
}

Kart::Input KartWindow::playerInput() const
{
    Kart::Input in;
    if (m_raw && m_raw->active())
    {
        const bool up = m_raw->down(RawKeyboard::Up), down = m_raw->down(RawKeyboard::Down);
        const bool left = m_raw->down(RawKeyboard::Left), right = m_raw->down(RawKeyboard::Right);
        in.throttle = up && down ? (m_raw->lastVertical() == RawKeyboard::Down ? -1.0 : 1.0) : (up ? 1.0 : 0.0) - (down ? 1.0 : 0.0);
        in.steer = left && right ? (m_raw->lastHorizontal() == RawKeyboard::Right ? -1.0 : 1.0) : (left ? 1.0 : 0.0) - (right ? 1.0 : 0.0);
        in.drift = m_raw->down(RawKeyboard::Drift);
        in.boost = m_raw->down(RawKeyboard::Boost);
        return in;
    }
    const bool up = m_keys.contains(Qt::Key_Up) || m_keys.contains(Qt::Key_W);
    const bool down = m_keys.contains(Qt::Key_Down) || m_keys.contains(Qt::Key_S);
    const bool left = m_keys.contains(Qt::Key_Left) || m_keys.contains(Qt::Key_A);
    const bool right = m_keys.contains(Qt::Key_Right) || m_keys.contains(Qt::Key_D);
    // both keys of a pair held (counter-steering: the new key goes down before the old one is up):
    // the one pressed last wins, nothing is cancelled out
    if (up && down)
        in.throttle = m_lastVertical == Qt::Key_Down ? -1.0 : 1.0;
    else
        in.throttle = (up ? 1.0 : 0.0) - (down ? 1.0 : 0.0);
    if (left && right)
        in.steer = m_lastHorizontal == Qt::Key_Right ? -1.0 : 1.0;
    else
        in.steer = (left ? 1.0 : 0.0) - (right ? 1.0 : 0.0);
    in.drift = m_keys.contains(kKeyDrift);
    in.boost = m_keys.contains(kKeyBoost);
    return in;
}

void KartWindow::tick()
{
    const double real = std::min(0.1, m_clock.nsecsElapsed() * 1e-9);
    m_clock.restart();
    m_wall += real;
    m_accum += real;
    if (m_raw)
    {
        if (isActiveWindow())
            m_raw->poll();
        else
            m_raw->clear();   // another window has the keyboard: nothing is pressed here
    }
    const Kart::Input in = playerInput();
    while (m_accum >= kStep)
    {
        m_race.step(kStep, in);
        m_accum -= kStep;
    }
    // best lap of all sessions
    if (m_race.karts[0].bestLap < m_bestEver)
    {
        m_bestEver = m_race.karts[0].bestLap;
        QSettings("KartRacer", "KartRacer").setValue("bestLap", m_bestEver);
    }
    updateActors();
    updateCamera(real);
    updateFrontCamera();
    updateHud();
    updateMinimap();
    m_renderWindow->Render();

    if (m_demo.enabled)
    {
        while (!m_demo.shots.empty() && m_wall >= m_demo.shots.front().first)
        {
            saveShot(m_demo.shots.front().second);
            m_demo.shots.erase(m_demo.shots.begin());
        }
        if (m_demo.quitAt > 0.0 && m_wall >= m_demo.quitAt)
            qApp->quit();
    }
}

void KartWindow::saveShot(const QString& path)
{
    const QImage img = path.endsWith("_ui.png") ? grab().toImage() : m_vtk->grabFramebuffer();
    img.save(path);
}

// =====================================================================
// per frame
// =====================================================================
void KartWindow::updateActors()
{
    for (size_t i = 0; i < m_race.karts.size(); ++i)
    {
        const Kart& k = m_race.karts[i].kart;
        k.toTransform(m_kartTransforms[i]);
        vtkTransform* st = m_shadowTransforms[i];
        st->Identity();
        st->PostMultiply();
        st->Scale(1.25, 0.82, 1.0);
        st->RotateZ(k.heading * 180.0 / kPi);
        st->Translate(k.x, k.y, m_race.track.surfaceZ(k.s) + 0.03);
    }
    for (size_t i = m_race.karts.size(); i < 4; ++i)
    {
        m_shadowTransforms[i]->Identity();
        m_shadowTransforms[i]->Translate(0, 0, -100.0);
    }
    // booster flames (flicker), orange = booster / pad, blue = instant boost
    for (size_t i = 0; i < 4; ++i)
        for (int side = 0; side < 2; ++side)
        {
            vtkActor* a = m_flames[i * 2 + side];
            if (i >= m_race.karts.size() || m_race.karts[i].kart.boostTime <= 0.0)
            {
                a->SetVisibility(false);
                continue;
            }
            const Kart& k = m_race.karts[i].kart;
            const double flick = 0.75 + 0.25 * std::sin(m_wall * 47.0 + side * 2.1 + i) + 0.15 * std::sin(m_wall * 83.0 + i);
            const double len = (k.boostKind == 2 ? 0.9 : 1.3) * flick;
            vtkTransform* t = m_flameTransforms[i * 2 + side];
            t->Identity();
            t->PostMultiply();
            t->Scale(len, 1.0 + 0.3 * flick, 1.0 + 0.3 * flick);
            t->Translate(-1.08, side ? 0.22 : -0.22, 0.42);
            t->Concatenate(m_kartTransforms[i]->GetMatrix());
            a->GetProperty()->SetColor(k.boostKind == 2 ? 0.35 : 1.0, k.boostKind == 2 ? 0.75 : 0.55 + 0.25 * flick,
                                       k.boostKind == 2 ? 1.0 : 0.1);
            a->SetVisibility(true);
        }

    // ghost: where my best lap was at this point of the current lap
    double g[5];
    const bool ghost = m_ghostAction->isChecked() && m_race.state == Race::State::Racing && !m_race.karts[0].finished &&
                       m_race.ghostPose(m_race.time - m_race.karts[0].lapStart, g);
    m_ghostActor->SetVisibility(ghost);
    if (ghost)
    {
        m_ghostTransform->Identity();
        m_ghostTransform->PostMultiply();
        m_ghostTransform->RotateY(-g[4] * 180.0 / kPi);
        m_ghostTransform->RotateZ(g[3] * 180.0 / kPi);
        m_ghostTransform->Translate(g[0], g[1], g[2]);
    }
}

void KartWindow::updateCamera(double dt)
{
    const Kart& k = m_race.karts[0].kart;
    vtkCamera* cam = m_renderer->GetActiveCamera();
    const double c = std::cos(k.heading), s = std::sin(k.heading);
    double pos[3], foc[3], up[3] = { 0, 0, 1 };
    double angle = 62.0;
    if (m_camera == CamCockpit)
    {
        const double ex = -0.25, ez = 1.22;
        pos[0] = k.x + c * ex; pos[1] = k.y + s * ex; pos[2] = k.z + ez;
        foc[0] = pos[0] + c * 10.0; foc[1] = pos[1] + s * 10.0; foc[2] = pos[2] - 0.6 + 10.0 * std::tan(k.pitch);
        std::copy(pos, pos + 3, m_camPos);
        std::copy(foc, foc + 3, m_camFocus);
        angle = 75.0;
    }
    else if (m_camera == CamTop)
    {
        pos[0] = k.x - c * 6.0; pos[1] = k.y - s * 6.0; pos[2] = k.z + 55.0;
        foc[0] = k.x + c * 6.0; foc[1] = k.y + s * 6.0; foc[2] = k.z;
        up[0] = c; up[1] = s; up[2] = 0.0;
        std::copy(pos, pos + 3, m_camPos);
        std::copy(foc, foc + 3, m_camFocus);
        angle = 45.0;
    }
    else
    {
        // chase: behind and above, lags the yaw a little (shows the drift angle)
        pos[0] = k.x - c * 6.3; pos[1] = k.y - s * 6.3; pos[2] = k.z + 2.5;
        foc[0] = k.x + c * 4.0; foc[1] = k.y + s * 4.0; foc[2] = k.z + 0.9;
        if (!m_camInit)
        {
            std::copy(pos, pos + 3, m_camPos);
            std::copy(foc, foc + 3, m_camFocus);
        }
        const double a = std::min(1.0, dt * 9.0), b = std::min(1.0, dt * 14.0);
        for (int i = 0; i < 3; ++i)
        {
            m_camPos[i] += (pos[i] - m_camPos[i]) * a;
            m_camFocus[i] += (foc[i] - m_camFocus[i]) * b;
        }
        m_camPos[2] = std::max(m_camPos[2], k.z + 1.8);
        if (k.boostTime > 0.0)
            angle = 80.0;   // speed feeling
    }
    m_camInit = true;
    const double va = cam->GetViewAngle();
    cam->SetViewAngle(va + (angle - va) * std::min(1.0, dt * 5.0));
    cam->SetPosition(m_camPos);
    cam->SetFocalPoint(m_camFocus);
    cam->SetViewUp(up);
    cam->SetClippingRange(0.2, 5000.0);
}

void KartWindow::updateFrontCamera()
{
    if (!m_frontCamAction->isChecked())
        return;
    const Kart& k = m_race.karts[0].kart;
    const double c = std::cos(k.heading), s = std::sin(k.heading);
    vtkCamera* cam = m_front->GetActiveCamera();
    const double* l = KartShapes::kCamera;
    const double p[3] = { k.x + c * l[0] - s * l[1], k.y + s * l[0] + c * l[1], k.z + l[2] };
    cam->SetPosition(p);
    cam->SetFocalPoint(p[0] + c * 10.0, p[1] + s * 10.0, p[2] + 10.0 * std::tan(k.pitch) - 0.3);
    cam->SetViewUp(0, 0, 1);
    cam->SetClippingRange(0.08, 3000.0);
}

void KartWindow::updateHud()
{
    const auto& me = m_race.karts[0];
    const Kart& k = me.kart;
    const int n = static_cast<int>(m_race.karts.size());
    const bool racing = m_race.state != Race::State::Countdown;
    const double lapTime = racing ? m_race.time - me.lapStart : 0.0;

    m_lapText->SetInput(QString(ko(u8"랩 %1 / %2")).arg(std::min(me.lap + 1, Race::kLaps)).arg(Race::kLaps).toUtf8().constData());
    m_timeText->SetInput(QString(ko(u8"시간  %1\n이번 랩  %2\n최고 랩  %3\n역대 최고  %4"))
                             .arg(fmtTime(std::max(0.0, me.finished ? me.finishTime : m_race.time)))
                             .arg(fmtTime(me.finished ? 1e9 : lapTime))
                             .arg(fmtTime(me.bestLap))
                             .arg(fmtTime(m_bestEver))
                             .toUtf8().constData());
    const int place = me.finished ? me.place : m_race.placeOf(0);
    m_placeText->SetInput(QString(ko(u8"%1위 / %2")).arg(place).arg(n).toUtf8().constData());
    m_speedText->SetInput(QString("%1 km/h").arg(static_cast<int>(std::round(k.speed() * 3.6))).toUtf8().constData());

    // countdown 3 2 1 GO
    if (m_race.state == Race::State::Countdown)
        m_centerText->SetInput(QString::number(static_cast<int>(std::ceil(-m_race.time))).toUtf8().constData());
    else if (m_race.time < 1.0)
        m_centerText->SetInput("GO!");
    else
        m_centerText->SetInput("");

    // F2: the keys the game actually receives (if one stays dark while pressed, the keyboard blocks it)
    if (m_showKeys)
    {
        const Kart::Input in = playerInput();
        auto on = [](bool b, const char* s) { return QString(b ? QString("[%1]") : QString(" %1 ")).arg(ko(s)); };
        m_keysText->SetInput((on(in.steer > 0.0, u8"←") + on(in.throttle > 0.0, u8"↑") + on(in.throttle < 0.0, u8"↓") +
                              on(in.steer < 0.0, u8"→") + on(in.drift, "Shift") + on(in.boost, "Ctrl") +
                              QString(k.drifting ? ko(u8"  드리프트 %1°").arg(static_cast<int>(std::abs(k.slipAngle()) * 57.3)) : QString()))
                                 .toUtf8().constData());
    }
    else
        m_keysText->SetInput("");

    // no pop-up words: boosts show as flames / speed lines, the instant-boost moment as a glowing gauge
    m_msgText->SetInput("");
    m_driftText->SetInput("");

    // results
    if (me.finished || m_race.state == Race::State::Finished)
    {
        std::vector<int> order(n);
        for (int i = 0; i < n; ++i)
            order[i] = i;
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            const auto& ea = m_race.karts[a];
            const auto& eb = m_race.karts[b];
            const int pa = ea.finished ? ea.place : 100 + m_race.placeOf(a);
            const int pb = eb.finished ? eb.place : 100 + m_race.placeOf(b);
            return pa < pb;
        });
        QString r = ko(u8"🏁 레이스 결과\n");
        int shown = 1;
        for (int i : order)
        {
            const auto& e = m_race.karts[i];
            r += QString(ko(u8"\n%1위  %2   %3   (최고 랩 %4)"))
                     .arg(shown++)
                     .arg(ko(e.nameKo), -4)
                     .arg(e.finished ? fmtTime(e.finishTime) : ko(u8"주행 중"))
                     .arg(fmtTime(e.bestLap));
        }
        r += ko(u8"\n\nR = 다시 시작");
        m_resultText->SetInput(r.toUtf8().constData());
        m_resultText->SetVisibility(true);
    }
    else
        m_resultText->SetVisibility(false);

    // boost gauge (bottom center) + two slots
    int* sz = m_renderWindow->GetSize();
    const double W = sz[0], H = sz[1];
    vtkNew<vtkPoints> pts;
    vtkNew<vtkCellArray> polys;
    vtkNew<vtkUnsignedCharArray> col;
    col->SetNumberOfComponents(4);
    auto quad = [&](double x0, double y0, double x1, double y1, const unsigned char c[4]) {
        const vtkIdType a = pts->InsertNextPoint(x0, y0, 0), b = pts->InsertNextPoint(x1, y0, 0),
                        d = pts->InsertNextPoint(x1, y1, 0), e = pts->InsertNextPoint(x0, y1, 0);
        const vtkIdType q[4] = { a, b, d, e };
        polys->InsertNextCell(4, q);
        for (int i = 0; i < 4; ++i)
            col->InsertNextTypedTuple(c);
    };
    const double gw = std::min(420.0, W * 0.3), gh = 16.0, gx = 0.5 * W - 0.5 * gw, gy = H * 0.055;
    const unsigned char back[4] = { 10, 14, 22, 190 }, fill[4] = { 40, 220, 255, 235 }, full[4] = { 255, 150, 30, 240 },
                        slotOff[4] = { 40, 48, 60, 200 };
    if (k.instantWindow > 0.0)
    {
        // the moment for the instant boost: the gauge frame glows blue
        const unsigned char glow[4] = { 80, 170, 255, static_cast<unsigned char>(120 + 120 * (k.instantWindow / 0.45)) };
        quad(gx - 8, gy - 8, gx + gw + 8, gy + gh + 8, glow);
    }
    quad(gx - 3, gy - 3, gx + gw + 3, gy + gh + 3, back);
    quad(gx, gy, gx + gw * std::clamp(k.gauge, 0.0, 1.0), gy + gh, k.drifting ? full : fill);
    for (int b = 0; b < 2; ++b)
    {
        const double sx = gx + gw + 14 + b * 38;
        quad(sx, gy - 6, sx + 30, gy + gh + 6, b < k.boosts ? full : slotOff);
    }
    if (k.boostTime > 0.0)   // boost streak bar
        quad(gx, gy + gh + 6, gx + gw * std::min(1.0, k.boostTime / 2.85), gy + gh + 10, full);
    if (k.boostTime > 0.0)
    {
        // speed lines streaming out from the screen center
        const unsigned char line[4] = { 255, 255, 255, 70 };
        for (int i = 0; i < 26; ++i)
        {
            const double a = i * 2.0 * kPi / 26.0 + 0.37 * i;
            const double phase = std::fmod(m_wall * 3.0 + i * 0.37, 1.0);
            const double r0 = (0.32 + 0.45 * phase) * std::max(W, H) * 0.5, r1 = r0 + 0.10 * std::max(W, H);
            const double cx = 0.5 * W, cy = 0.55 * H, ca = std::cos(a), sa = std::sin(a);
            const double wdt = 1.6;
            const vtkIdType p0 = pts->InsertNextPoint(cx + ca * r0 - sa * wdt, cy + sa * r0 + ca * wdt, 0);
            const vtkIdType p1 = pts->InsertNextPoint(cx + ca * r1 - sa * wdt, cy + sa * r1 + ca * wdt, 0);
            const vtkIdType p2 = pts->InsertNextPoint(cx + ca * r1 + sa * wdt, cy + sa * r1 - ca * wdt, 0);
            const vtkIdType p3 = pts->InsertNextPoint(cx + ca * r0 + sa * wdt, cy + sa * r0 - ca * wdt, 0);
            const vtkIdType q[4] = { p0, p1, p2, p3 };
            polys->InsertNextCell(4, q);
            for (int c = 0; c < 4; ++c)
                col->InsertNextTypedTuple(line);
        }
    }
    m_gaugePoly->SetPoints(pts);
    m_gaugePoly->SetPolys(polys);
    m_gaugePoly->GetPointData()->SetScalars(col);
    m_gaugePoly->Modified();
}

void KartWindow::updateMinimap()
{
    int* sz = m_renderWindow->GetSize();
    const double box = std::min(240.0, sz[1] * 0.3), x0 = 14.0, y0 = 14.0;
    double b[4];
    m_race.track.bounds(b);
    const double span = std::max(b[1] - b[0], b[3] - b[2]) + 20.0;
    auto map = [&](double x, double y, double& px, double& py) {
        px = x0 + (x - b[0] + 10.0) / span * box;
        py = y0 + (y - b[2] + 10.0) / span * box;
    };
    {
        vtkNew<vtkPoints> pts;
        vtkNew<vtkCellArray> lines;
        vtkNew<vtkUnsignedCharArray> col;
        col->SetNumberOfComponents(4);
        const auto& xs = m_race.track.xs();
        const auto& ys = m_race.track.ys();
        const int N = static_cast<int>(xs.size());
        lines->InsertNextCell(N / 4 + 1);
        for (int i = 0; i <= N; i += 4)
        {
            const int j = i % N;
            double px, py;
            map(xs[j], ys[j], px, py);
            lines->InsertCellPoint(pts->InsertNextPoint(px, py, 0));
            const bool up = m_race.track.elevated(j * 0.5);
            const unsigned char c[4] = { static_cast<unsigned char>(up ? 255 : 230), static_cast<unsigned char>(up ? 200 : 230),
                                         static_cast<unsigned char>(up ? 90 : 235), 230 };
            col->InsertNextTypedTuple(c);
        }
        m_minimapTrack->SetPoints(pts);
        m_minimapTrack->SetLines(lines);
        m_minimapTrack->GetPointData()->SetScalars(col);
        m_minimapTrack->Modified();
    }
    {
        vtkNew<vtkPoints> pts;
        vtkNew<vtkCellArray> polys;
        vtkNew<vtkUnsignedCharArray> col;
        col->SetNumberOfComponents(4);
        for (size_t i = m_race.karts.size(); i-- > 0;)
        {
            const auto& e = m_race.karts[i];
            const double* c = Palette::color(e.paint);
            const unsigned char cc[4] = { static_cast<unsigned char>(255 * c[0]), static_cast<unsigned char>(255 * c[1]),
                                          static_cast<unsigned char>(255 * c[2]), 255 };
            double px, py;
            map(e.kart.x, e.kart.y, px, py);
            const double r = i == 0 ? 7.0 : 5.5;
            const vtkIdType base = pts->GetNumberOfPoints();
            polys->InsertNextCell(12);
            for (int a = 0; a < 12; ++a)
            {
                pts->InsertNextPoint(px + r * std::cos(a * kPi / 6), py + r * std::sin(a * kPi / 6), 0);
                polys->InsertCellPoint(base + a);
                col->InsertNextTypedTuple(cc);
            }
        }
        m_minimapDots->SetPoints(pts);
        m_minimapDots->SetPolys(polys);
        m_minimapDots->GetPointData()->SetScalars(col);
        m_minimapDots->Modified();
    }
}

// =====================================================================
// input, picking
// =====================================================================
void KartWindow::keyEvent(int key, bool down)
{
    if (key == kKeyBoost || key == kKeyDrift)
    {
        if (down) m_keys.insert(key); else m_keys.remove(key);
        return;
    }
    if (down)
    {
        if (key == Qt::Key_R) { restartRace(); return; }
        if (key == Qt::Key_C) { m_cameraCombo->setCurrentIndex((m_cameraCombo->currentIndex() + 1) % 3); return; }
        if (key == Qt::Key_G) { m_ghostAction->toggle(); return; }
        if (key == Qt::Key_F1) { m_helpDock->setVisible(!m_helpDock->isVisible()); return; }
        if (key == Qt::Key_F2) { m_showKeys = !m_showKeys; return; }
        if (key == Qt::Key_Escape) { m_pids->clearSelection(); return; }
        if (key == Qt::Key_W) key = Qt::Key_Up;
        if (key == Qt::Key_S) key = Qt::Key_Down;
        if (key == Qt::Key_A) key = Qt::Key_Left;
        if (key == Qt::Key_D) key = Qt::Key_Right;
        if (key == Qt::Key_Left || key == Qt::Key_Right) m_lastHorizontal = key;
        if (key == Qt::Key_Up || key == Qt::Key_Down) m_lastVertical = key;
        m_keys.insert(key);
    }
    else
    {
        if (key == Qt::Key_W) key = Qt::Key_Up;
        if (key == Qt::Key_S) key = Qt::Key_Down;
        if (key == Qt::Key_A) key = Qt::Key_Left;
        if (key == Qt::Key_D) key = Qt::Key_Right;
        m_keys.remove(key);
    }
}

bool KartWindow::eventFilter(QObject* obj, QEvent* ev)
{
    if (ev->type() == QEvent::KeyPress || ev->type() == QEvent::KeyRelease)
    {
        auto* ke = static_cast<QKeyEvent*>(ev);
        if (!ke->isAutoRepeat())
        {
            int key = ke->key();
            // numeric keypad 8 / 5 / 4 / 6 (with or without NumLock) = up / down / left / right
            if (ke->modifiers() & Qt::KeypadModifier)
            {
                switch (key)
                {
                case Qt::Key_8: key = Qt::Key_Up; break;
                case Qt::Key_5: case Qt::Key_Clear: key = Qt::Key_Down; break;
                case Qt::Key_4: key = Qt::Key_Left; break;
                case Qt::Key_6: key = Qt::Key_Right; break;
                default: break;
                }
            }
            // left Ctrl = boost, left Shift = drift (scan codes 0x1D / 0x2A; the right keys are 0x11D / 0x36)
            if (key == Qt::Key_Control && ke->nativeScanCode() == 0x1D)
                key = kKeyBoost;
            if (key == Qt::Key_Shift && ke->nativeScanCode() == 0x2A)
                key = kKeyDrift;
            keyEvent(key, ev->type() == QEvent::KeyPress);
        }
        return true;
    }
    if (ev->type() == QEvent::FocusOut)
        m_keys.clear();
    if (obj == m_vtk && ev->type() == QEvent::MouseButtonPress)
    {
        m_pressPos = static_cast<QMouseEvent*>(ev)->position().toPoint();
        m_vtk->setFocus();
    }
    if (obj == m_vtk && ev->type() == QEvent::MouseButtonRelease)
    {
        const QPoint p = static_cast<QMouseEvent*>(ev)->position().toPoint();
        if ((p - m_pressPos).manhattanLength() < 5)
        {
            const double dpr = m_vtk->devicePixelRatioF();
            pick(static_cast<int>(p.x() * dpr), m_renderWindow->GetSize()[1] - static_cast<int>(p.y() * dpr) - 1);
        }
        return true;
    }
    return QMainWindow::eventFilter(obj, ev);
}

void KartWindow::pick(int x, int y)
{
    m_picker->Pick(x, y, 0.0, m_renderer);
    vtkActor* a = m_picker->GetActor();
    const int pid = a ? m_pids->findPidByActor(a) : -1;
    if (pid < 0)
    {
        m_pids->clearSelection();
        m_tree->clearSelection();
        statusBar()->showMessage(ko(u8"선택 해제"), 3000);
        return;
    }
    selectPid(pid);
}

void KartWindow::selectPid(int pid)
{
    m_pids->setSelectedPid(pid);
    for (int i = 0; i < m_tree->topLevelItemCount(); ++i)
    {
        QTreeWidgetItem* it = m_tree->topLevelItem(i);
        if (it->data(0, Qt::UserRole).toInt() == pid)
            m_tree->setCurrentItem(it);
    }
    const auto git = m_grids.find(pid);
    const long long cells = git != m_grids.end() ? static_cast<long long>(git->second->GetNumberOfCells()) : 0;
    statusBar()->showMessage(QString("PID %1  ").arg(pid) + ko(Track::pidNameKo(pid)) +
                             QString(ko(u8"  ·  육면체 셀 %1개")).arg(cells), 6000);
}
