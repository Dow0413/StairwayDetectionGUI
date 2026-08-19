#ifndef PCLVIEWER_H
#define PCLVIEWER_H

#ifndef Q_MOC_RUN

#include <iostream>
#include <stack>

// Qt
#include <QMainWindow>
#include <QFileDialog>

// Point Cloud Library
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>

// Eigen Library
#include <Eigen/Dense>

// Visualization Toolkit (VTK)
#include <vtkRenderWindow.h>

#include <stairs/preanalysis.h>

#include <stairs/regions.h>

#include <stairs/regiongrowing.h>
#include <stairs/voxSAC.h>
#include <stairs/splitmerge.h>

#include <stairs/planeshape.h>
#include <stairs/recognition.h>

#include <stairs/Stairs.h>

#include <vtkVersion.h>
#include <vtkPlaneSource.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <vtkRenderWindow.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkRenderWindowInteractor.h>

#include <vtkLookupTable.h>
#include <vtkFloatArray.h>
#include <vtkCellData.h>
#include <vtkCommand.h>
#include <vtkLineSource.h>
#include <vtkTextActor.h>

#endif

typedef pcl::PointXYZ PointT;
typedef pcl::PointNormal PointNT;
typedef pcl::Normal Normal;
typedef pcl::PointXYZRGB PointTC;

typedef pcl::PointCloud<PointT> PointCloudT;
typedef pcl::PointCloud<PointNT> PointCloudN;
typedef pcl::PointCloud<Normal> NormalCloud;
typedef pcl::PointCloud<PointTC> PointCloudC;

namespace Ui
{
  class PCLViewer;
}

class ZLinesCameraCallback;
class CloudConfigDialog;

class PCLViewer : public QMainWindow
{
  Q_OBJECT

public:
  explicit PCLViewer (QWidget *parent = 0);
  ~PCLViewer ();

public slots:
  /** @brief Triggered whenever the "Load file" button is clicked */
  void loadFileButtonPressed();

  void regionGrowingButtonPressed();

  void voxelSacButtonPressed();
  void splitMergeButtonPressed();

  void filterCloud();
  void preanalysis();
  void makeColored(PointCloudT::Ptr tempCloud);

  void drawAllSol();

  void loadFile(std::string selecFile);
  void loadSettings(std::string fileName);

  void psGo(int mehtod);
//  void psStairRailGo();

  void psShow();

  void unmarkButtons();

  void rgAtSeed();
  void rgAtNeigh();
  void rgRdSeed();
  void rgRdNeigh();
  void showOrig();

  void recStairs();

  void showSegRegMap();
  void showSegNorMap();

  void showPREregMap();
  void showPREnorMap();

  void completeRun();

  void refine();

  void extractFloors();

  void showFilterRegMap();

  void showStairsOnly();

  void saveStairsOnly();

  void showGround();

  void showTraversable();

  void saveTraversable();

  void addBox();

  void removePointsInBox();

  void saveBoxResult();

  void toggleShowZ();

  void openCloudConfig();
  void applyCloudColorMode (int mode);
  void applyCloudOpacity (double value);
  void applyCloudDownsample (bool enabled, double voxel);
  void applyCloudPointSize (int size);
  void commitCloudConfig();
  void revertCloudConfig();

protected:
  pcl::visualization::PCLVisualizer::Ptr viewer;
  PointCloudT::Ptr mainCloud;

  PointCloudT::Ptr refCloud;
  PointCloudT::Ptr showRefCloud;

  PointCloudT::Ptr prepCloud;

  NormalCloud::Ptr prepNomalCloud;
  PointCloudT floorPC;

  PointCloudC::Ptr activeCloud;
  PointCloudC::Ptr visibleCloud;
  PointCloudC::Ptr visibleFloor;
  PointCloudT::Ptr backCloud;
  PointCloudT::Ptr restCloud;

  PointCloudT centerCloud;

  PointCloudC prepNorMap;

  PointCloudC rgRegMap;
  PointCloudC rgNorMap;

  PointCloudC filterRegMap;
  PointCloudC filterNorMap;

  PointCloudC stairsOnlyCloud;

  PointCloudT groundCloud;
  PointCloudC traversableCloud;

  PointCloudC stairsPartCloud;

  regions regSeg;

  regions filteredRegions;
  StairVector detectedStairs;
  regions activeRegion;

  regions stairTreads;
  regions stairRises;

  regions stairRiseFilteredRegions;
  regions stairTreadFilteredRegions;

  planeshape psProc;

  bool refCreated;
  bool showBackground;

  int autoCounter;
  int autoCounter2;
  int autoCounter3;
  int measuredPoints;

  std::stack<vtkSmartPointer<vtkActor> > vtkPointVec;

  bool loadingFile;

	Eigen::Vector3d camPos1;
	Eigen::Vector3d camView1;
	Eigen::Vector3d port1;

	Eigen::Vector3d camPos2;
	Eigen::Vector3d camView2;
	Eigen::Vector3d port2;

  std::string currFileName;

private:
  Ui::PCLViewer *ui;

  void extractGround();
  void buildTraversable();

  void drawBox();
  void keyboardEventOccurred (const pcl::visualization::KeyboardEvent &event);

  void updateZLines();
  void mouseEventOccurred (const pcl::visualization::MouseEvent &event);
  void pickZLineAt (int px, int py);
  void highlightSelectedZLine();
  void updateZHighlight();
  friend class ZLinesCameraCallback;

  bool boxActive;
  Eigen::Vector3f boxCenter;
  Eigen::Vector3f boxSize;
  float boxMoveStep;

  bool stairsPartCloudWithRail;

  // "Show Z" level-gauge overlay: purple lines at the floor heights, one movable
  // green line, and a camera locked to a level (XY-plane) side view.
  bool showZActive;
  bool showZUpdating;
  float showZGreenZ;
  float showZGreenStep;
  std::string showZCameraFile;
  Eigen::Vector2f showZCenter;
  float showZSpan;
  unsigned long showZObserverTag;
  std::vector<float> showZLineHeights;
  vtkSmartPointer<vtkCommand> showZCallback;
  int showZSelected;      // -1: none, -2: green line, >= 0: purple line index
  int showZPressX;
  int showZPressY;
  bool showZPressValid;
  std::vector<vtkSmartPointer<vtkLineSource> > showZLineSources;
  std::vector<vtkSmartPointer<vtkTextActor> > showZTextActors;
  std::vector<vtkSmartPointer<vtkActor> > showZLineActors;
  vtkSmartPointer<vtkLineSource> showZGreenSource;
  vtkSmartPointer<vtkTextActor> showZGreenText;
  vtkSmartPointer<vtkActor> showZGreenActor;

  // Cloud Config dialog (view-only styling of the displayed cloud):
  // color mode 0 = original, 1 = black, 2 = white, 3 = by height Z. The backup
  // holds the original colors of the current view so modes can be re-applied
  // whenever filterCloud() rebuilds the "cloud" actor.
  CloudConfigDialog *cloudConfigDialog;
  int cloudColorMode;
  double cloudOpacity;
  int cloudPointSize;
  bool cloudDispDownEnabled;
  double cloudDispDownVoxel;
  // Last configuration confirmed with OK in the Cloud Config dialog; a Close
  // (or Esc / window X) reverts the live values back to these.
  int cloudSavedColorMode;
  double cloudSavedOpacity;
  int cloudSavedPointSize;
  bool cloudSavedDownEnabled;
  double cloudSavedDownVoxel;
  int cloudViewVersion;
  int cloudColorBackupVersion;
  bool cloudColorBackupValid;
  PointCloudC cloudColorBackup;

  double downsampleRaster;

  bool floorVisible;
  bool origRGActive;

  double loadTime;
  double preTime;
  double neTime;
  double rgTime;
  double rgOrigTime;
  double rgOrigChillTime;
  double vsTime;
  double vsNeighTime;
  double smTime;
  double smNeighTime;
};

#endif // PCLVIEWER_H

