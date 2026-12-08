#pragma once

#include <QElapsedTimer>
#include <QMainWindow>
#include <QSet>

#include <map>
#include <memory>
#include <vector>

#include <vtkSmartPointer.h>

#include "PidActorManager.h"
#include "RawKeyboard.h"
#include "core/Race.h"

class QVTKOpenGLNativeWidget;
class QTreeWidget;
class QTreeWidgetItem;
class QComboBox;
class QAction;
class QTimer;
class QDockWidget;
class vtkGenericOpenGLRenderWindow;
class vtkRenderer;
class vtkTransform;
class vtkActor;
class vtkActor2D;
class vtkTextActor;
class vtkPolyData;
class vtkLookupTable;
class vtkCellPicker;
class vtkUnstructuredGrid;

struct DemoOptions
{
    bool enabled = false;
    bool autoDrive = false;
    int camera = 0;
    int ai = 3;
    std::vector<std::pair<double, QString>> shots;   // seconds, path
    double quitAt = -1.0;
};

class KartWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit KartWindow(const DemoOptions& demo = DemoOptions(), QWidget* parent = nullptr);
    ~KartWindow() override;

protected:
    bool eventFilter(QObject* obj, QEvent* ev) override;

private:
    enum Camera { CamChase = 0, CamCockpit, CamTop };

    void setupUi();
    void setupScene();
    void setupHud();
    void setupFrontCamera();
    void setupMinimap();
    void restartRace();
    void tick();
    Kart::Input playerInput() const;
    void updateActors();
    void updateCamera(double dt);
    void updateFrontCamera();
    void updateHud();
    void updateMinimap();
    void pick(int x, int y);
    void selectPid(int pid);
    void keyEvent(int key, bool down);
    void saveShot(const QString& path);

    Race m_race;
    DemoOptions m_demo;
    double m_wall = 0.0;   // real seconds since start (demo shots)

    QVTKOpenGLNativeWidget* m_vtk = nullptr;
    QTreeWidget* m_tree = nullptr;
    QComboBox* m_cameraCombo = nullptr;
    QComboBox* m_aiCombo = nullptr;
    QAction* m_ghostAction = nullptr;
    QAction* m_frontCamAction = nullptr;
    QDockWidget* m_helpDock = nullptr;
    QTimer* m_timer = nullptr;
    QElapsedTimer m_clock;
    double m_accum = 0.0;
    QSet<int> m_keys;
    int m_lastHorizontal = 0, m_lastVertical = 0;
    std::unique_ptr<RawKeyboard> m_raw;
    int m_camera = CamChase;
    double m_bestEver = 1e9;

    vtkSmartPointer<vtkGenericOpenGLRenderWindow> m_renderWindow;
    vtkSmartPointer<vtkRenderer> m_renderer, m_hud, m_front;
    vtkSmartPointer<vtkLookupTable> m_lut;
    vtkSmartPointer<vtkCellPicker> m_picker;
    std::unique_ptr<PidActorManager> m_pids;
    std::map<int, vtkSmartPointer<vtkUnstructuredGrid>> m_grids;
    std::vector<vtkSmartPointer<vtkTransform>> m_kartTransforms;   // per race entry
    std::vector<vtkSmartPointer<vtkTransform>> m_shadowTransforms;
    vtkSmartPointer<vtkTransform> m_ghostTransform;
    vtkSmartPointer<vtkActor> m_ghostActor;
    std::vector<vtkSmartPointer<vtkActor>> m_flames;
    std::vector<vtkSmartPointer<vtkTransform>> m_flameTransforms;
    double m_camPos[3] = { 0, 0, 0 }, m_camFocus[3] = { 0, 0, 0 };
    bool m_camInit = false;

    // HUD
    vtkSmartPointer<vtkTextActor> m_lapText, m_timeText, m_placeText, m_speedText, m_centerText, m_msgText,
        m_resultText, m_frontLabel, m_driftText;
    vtkSmartPointer<vtkPolyData> m_gaugePoly, m_minimapDots;
    vtkSmartPointer<vtkActor2D> m_gaugeActor, m_minimapActor, m_minimapDotsActor;
    vtkSmartPointer<vtkPolyData> m_minimapTrack;
    QPoint m_pressPos;
    bool m_showKeys = false;   // F2: which keys the game receives (keyboard ghosting check)
    vtkSmartPointer<vtkTextActor> m_keysText;
};
