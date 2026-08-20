#include <stairs/pclviewer.h>
#include <../build/ui_pclviewer.h>
#include <omp.h>
#include <stairs/thread_config.h>

#include <cmath>
#include <vector>
#include <algorithm>
#include <unordered_map>
#include <cstdint>
#include <QStringList>

#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/visualization/keyboard_event.h>
#include <pcl/visualization/mouse_event.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <stairs/floordialog.h>

#include <vtkTextProperty.h>
#include <vtkCamera.h>
#include <cstdio>

//using namespace std;

// Re-runs the level-camera clamp and the Z line placement before every render
// while "Show Z" is active, so the lines stay horizontal on screen.
class ZLinesCameraCallback : public vtkCommand
{
public:
	static ZLinesCameraCallback* New ()
	{
		return new ZLinesCameraCallback;
	}

	void SetViewer (PCLViewer* inputViewer)
	{
		viewer_ = inputViewer;
	}

	virtual void Execute (vtkObject*, unsigned long, void*)
	{
		if(viewer_)
			viewer_->updateZLines ();
	}

private:
	PCLViewer* viewer_;
};

PCLViewer::PCLViewer (QWidget *parent) :
  QMainWindow (parent),
  ui (new Ui::PCLViewer)
{
  ui->setupUi (this);
  this->setWindowTitle ("Stair detector");

  // Set up the QVTK window
  vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New ();
  vtkSmartPointer<vtkGenericOpenGLRenderWindow> renderWindow = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New ();
  renderWindow->AddRenderer (renderer);
  viewer.reset (new pcl::visualization::PCLVisualizer (renderer, renderWindow, "viewer", false));
  ui->qvtkWidget->setRenderWindow (renderWindow);
  viewer->setupInteractor (ui->qvtkWidget->interactor (), renderWindow);
  ui->qvtkWidget->update ();

  showBackground = true;
  loadSettings("Settings.txt");

  measuredPoints = 1356000;

  loadingFile = false;
  refCreated =false;
  origRGActive = false;

  // Connect "Load" button
  connect (ui->pushButton_load, SIGNAL(clicked ()), this, SLOT(loadFileButtonPressed ()));

  // Connect button for whole Stairway Detection
  connect (ui->pushButton_fullRun, SIGNAL(clicked ()), this, SLOT(completeRun ()));

  // Connect button for interactive floor Z extraction (histogram peak picking)
  connect (ui->pushButton_extractFloors, SIGNAL(clicked ()), this, SLOT(extractFloors ()));

  // Connect buttons to see different processing results
  connect (ui->pushButton_showOrig, SIGNAL(clicked ()), this, SLOT(showOrig ()));
  connect (ui->pushButton_rgRegMap, SIGNAL(clicked ()), this, SLOT(showSegRegMap ()));
  connect (ui->pushButton_rgNorMap, SIGNAL(clicked ()), this, SLOT(showSegNorMap ()));
  connect (ui->pushButton_PREregMap, SIGNAL(clicked ()), this, SLOT(showPREregMap ()));
  connect (ui->pushButton_PREnorMap, SIGNAL(clicked ()), this, SLOT(showPREnorMap ()));
  connect (ui->pushButton_psShowBoth, SIGNAL(clicked ()), this, SLOT(psShow ()));
  connect(ui->pushButton_drawAllSol,SIGNAL(clicked ()), this, SLOT(drawAllSol ()));
  connect(ui->pushButton_showStairsOnly,SIGNAL(clicked ()), this, SLOT(showStairsOnly ()));
  connect(ui->pushButton_saveStairsOnly,SIGNAL(clicked ()), this, SLOT(saveStairsOnly ()));
  connect(ui->pushButton_showGround,SIGNAL(clicked ()), this, SLOT(showGround ()));
  connect(ui->pushButton_showTraversable,SIGNAL(clicked ()), this, SLOT(showTraversable ()));
  connect(ui->pushButton_saveTraversable,SIGNAL(clicked ()), this, SLOT(saveTraversable ()));
  connect(ui->pushButton_addBox,SIGNAL(clicked ()), this, SLOT(addBox ()));
  connect(ui->pushButton_removeInBox,SIGNAL(clicked ()), this, SLOT(removePointsInBox ()));
  connect(ui->pushButton_saveBoxResult,SIGNAL(clicked ()), this, SLOT(saveBoxResult ()));
  connect(ui->pushButton_showZ,SIGNAL(clicked ()), this, SLOT(toggleShowZ ()));
  connect(ui->pushButton_cloudConfig,SIGNAL(clicked ()), this, SLOT(openCloudConfig ()));


  // Connect buttons that are mutually exclusive
  connect (ui->checkBox_rgAtSeed, SIGNAL(clicked ()), this, SLOT(rgAtSeed ()));
  connect (ui->checkBox_rgAtNeigh, SIGNAL(clicked ()), this, SLOT(rgAtNeigh ()));
  connect (ui->checkBox_rgRdSeed, SIGNAL(clicked ()), this, SLOT(rgRdSeed ()));
  connect (ui->checkBox_rgRdNeigh, SIGNAL(clicked ()), this, SLOT(rgRdNeigh ()));


  mainCloud.reset (new PointCloudT);
  prepCloud.reset (new PointCloudT);
  prepNomalCloud.reset(new NormalCloud);

  activeCloud.reset (new PointCloudC);
  visibleCloud.reset (new PointCloudC);

  floorVisible=true;

	camPos1 <<-6.67228,-6.76472,5.13496;
	camView1 << 0.248512,0.311137,0.917298;
	port1 << 0.353083,1.48043,0.435009;

	camPos2 << -4.46804,-1.46859,3.29821;
	camView2 <<0.408491,0.0417931,0.911805;
	port2 << 0.338004,0.049671,1.0755;

  viewer->addPointCloud (activeCloud, "cloud");
  viewer->setBackgroundColor (255,255,255);
  viewer->resetCamera ();
//  viewer->addCoordinateSystem(1.0,2.0,0.0,-1.0);
  ui->qvtkWidget->update ();

  autoCounter = 0;

  boxActive = false;
  boxCenter = Eigen::Vector3f::Zero ();
  boxSize = Eigen::Vector3f::Ones ();
  boxMoveStep = 0.1f;

  stairsPartCloudWithRail = true;

  showZActive = false;
  showZUpdating = false;
  showZGreenZ = 0.0f;
  showZGreenStep = 0.05f;
  showZSpan = 1.0f;
  showZObserverTag = 0;
  showZSelected = -1;
  showZPressValid = false;

  cloudConfigDialog = NULL;
  cloudColorMode = 0;
  cloudOpacity = 1.0;
  cloudPointSize = 5;
  cloudDispDownEnabled = true;
  cloudDispDownVoxel = 0.02;
  cloudSavedColorMode = 0;
  cloudSavedOpacity = 1.0;
  cloudSavedPointSize = 5;
  cloudSavedDownEnabled = true;
  cloudSavedDownVoxel = 0.02;
  cloudViewVersion = 0;
  cloudColorBackupVersion = -1;
  cloudColorBackupValid = false;

  // Move / fine-tune the box with the keyboard (W/S=X, A/D=Y, Q/E=Z).
  viewer->registerKeyboardCallback ([this] (const pcl::visualization::KeyboardEvent &e)
  {
    keyboardEventOccurred (e);
  });

  // Click on a Z line (Show Z mode) to center the view on it.
  viewer->registerMouseCallback ([this] (const pcl::visualization::MouseEvent &e)
  {
    mouseEventOccurred (e);
  });
}



// Stair Detection

void PCLViewer::recStairs()
{
	psProc.setInputRegions(regSeg);

    double pfS = pcl::getTime();
    Eigen::Vector2f psWidth;
    psWidth[0] = ui ->doubleSpinBox_psScWidthMin->value();
    psWidth[1] = ui ->doubleSpinBox_psScWidthMax->value();

    Eigen::Vector2f psHeight;
    psHeight[0] = ui ->doubleSpinBox_psScHeightMin->value();
    psHeight[1] = ui ->doubleSpinBox_psScHeightMax->value();

    Eigen::Vector2f psDepth;
    psDepth[0] = ui ->doubleSpinBox_psScDepthMin->value();
    psDepth[1] = ui ->doubleSpinBox_psScDepthMax->value();


    psProc.setAngleMargin(ui ->doubleSpinBox_psScMarg->value());
    psProc.setWidthReq(psWidth);
    psProc.setRiserHeight(psHeight);
    psProc.setTreadDepth(psDepth);


    psProc.filterSc(stairTreads, stairRises);

    double pfE = pcl::getTime();

    double refS = pcl::getTime();
    refine();
    double refE = pcl::getTime();
}


void PCLViewer::refine()
{
    //filteredRegions
    centerCloud.clear();

    recognition stairDetect;

//    stairDetect.setGraphMeth((ui->checkBox_recSearchMeth->isChecked()));

    int mode = ui->comboBox_recInputMode->currentIndex();

	stairDetect.setInputRegions(regSeg);

    Eigen::Vector2f nDistance;
    nDistance[0] = ui ->doubleSpinBox_recNDMin->value();
    nDistance[1] = ui ->doubleSpinBox_recNDMax->value();

    Eigen::Vector2f pDistance;
    pDistance[0] = ui ->doubleSpinBox_recPDMin->value();
    pDistance[1] = ui ->doubleSpinBox_recPDMax->value();


    Eigen::Vector2f psWidth;
    psWidth[0] = ui ->doubleSpinBox_psScWidthMin->value();
    psWidth[1] = ui ->doubleSpinBox_psScWidthMax->value();
    stairDetect.setWidthReq(psWidth);

    stairDetect.setParFlag(ui->checkBox_recParFlag->isChecked());
    stairDetect.setParAngle(ui ->doubleSpinBox_recParAngle->value());

    stairDetect.setNDFlag(ui->checkBox_recNDFlag->isChecked());
    stairDetect.setNDistance(nDistance);

    stairDetect.setPDFlag(ui->checkBox_recPDFlag->isChecked());
    stairDetect.setPDistance(pDistance);
//
    stairDetect.setFloorFlag(false);// true for known floor - false for unknown (floor should be at z = 0.0)
    stairDetect.setWidthFlag(ui->checkBox_recWidthFlag->isChecked());
//
    stairDetect.setUpdateFlag(false);
    stairDetect.setOptimizeFlag(ui->checkBox_recOptimize->isChecked());

    stairDetect.setStairRailFlag(false);

    stairDetect.setStairTreadRegions(stairTreads);
    stairDetect.setStairRiseRegions(stairRises);

    stairDetect.run(detectedStairs);
    std::cout<<"Size is: "<<detectedStairs.size()<<std::endl;

    drawAllSol();


	  ui->pushButton_PREregMap->setEnabled(true);
	  ui->pushButton_PREnorMap->setEnabled(true);
	  ui->pushButton_rgRegMap->setEnabled(true);
	  ui->pushButton_rgNorMap->setEnabled(true);
	  ui->pushButton_psShowBoth->setEnabled(true);
	  ui->pushButton_drawAllSol->setEnabled(true);
	  ui->pushButton_showStairsOnly->setEnabled(true);
	  ui->pushButton_saveStairsOnly->setEnabled(true);
	  ui->pushButton_showGround->setEnabled(true);
	  ui->pushButton_showTraversable->setEnabled(true);
	  ui->pushButton_saveTraversable->setEnabled(true);
}


void PCLViewer::drawAllSol ()
{
	  unmarkButtons();
	  ui->pushButton_drawAllSol->setStyleSheet("background-color: lightblue");
	filterRegMap.clear();
	std::cout<<"Size is: "<<detectedStairs.size()<<std::endl;
	if(detectedStairs.size()>0)
	{
		for(int stairCoeffIdx =0; stairCoeffIdx < detectedStairs.size(); stairCoeffIdx++)
		{
			Stairs stairCoefficients;
			stairCoefficients = detectedStairs.at(stairCoeffIdx);

			float steigung = atan(stairCoefficients.dir[2] / sqrt(pow(stairCoefficients.dir[0],2) + pow(stairCoefficients.dir[1],2)));

			std::cout<<std::endl<<"Step depth:   "<<round(1000*sqrt(pow(stairCoefficients.dir[0],2) + pow(stairCoefficients.dir[1],2)))<<std::endl;
			std::cout<<"Step height:  "<<round(1000*stairCoefficients.dir[2])<<std::endl;
			std::cout<<"Step width:   "<<round(1000*stairCoefficients.width)<<std::endl;
			std::cout<<"Slope is:     "<<round(100*steigung/M_PI*180)<<std::endl;
			std::cout<<"Amount of stair parts: "<<stairCoefficients.size()<<std::endl<<std::endl;

			float stairAngle = atan2(stairCoefficients.dir[1],stairCoefficients.dir[0]);
			float xStairDist = stairCoefficients.pos[0];
			float yStairDist = stairCoefficients.pos[1];

			Eigen::Vector2f sepDist;
			sepDist[0] = cos(stairAngle) * xStairDist + sin(stairAngle) * yStairDist;
			sepDist[1] = - sin(stairAngle) * xStairDist + cos(stairAngle) * yStairDist;

			std::cout<<"Dist in X is: "<<round(1000*(stairCoefficients.pos[0]-0.2))<<std::endl;
			std::cout<<"Dist in Y is: "<<round(1000*stairCoefficients.pos[1])<<std::endl;

	//        std::cout<<"Distance is:  "<<round(1000*sqrt(pow(stairCoefficients.pos[0]-0.2,2) + pow(stairCoefficients.pos[1],2)))<<std::endl<<std::endl;

			std::cout<<"Dist par is:  "<<round(1000*sepDist[0])<<std::endl;
			std::cout<<"Dist ort is:  "<<round(1000*sepDist[1])<<std::endl;
			std::cout<<"Anchor point is: "<<stairCoefficients.anchPoint<<std::endl;

//	        std::cout<<"Dist in X is: "<<round(1000*(stairCoefficients.pos[0]))<<" mm"<<std::endl;
//			std::cout<<"Dist in Y is: "<<round(1000*stairCoefficients.pos[1])<<" mm"<<std::endl;


			std::cout<<"Angle is:     "<<round(100*atan2(stairCoefficients.dir[1],stairCoefficients.dir[0])/M_PI*180)<<std::endl;

			if(ui->checkBox_recPartCol->isChecked())
				filterRegMap += detectedStairs.getColoredParts(stairCoeffIdx);
			else
				filterRegMap += detectedStairs.getColoredCloud(stairCoeffIdx);
		}
		activeRegion = detectedStairs.getAllRegions();

		filterNorMap = detectedStairs.getColoredParts();

		showFilterRegMap();
	}


	viewer->removeAllShapes();

	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}


	for(int stairSol = 0; stairSol < detectedStairs.size(); stairSol ++)
	{
		Stairs stairCoefficients = detectedStairs.at(stairSol);



		Eigen::Vector3f coeffDir = stairCoefficients.dir;

		Eigen::Vector3f stairNorm;
		stairNorm = stairCoefficients.dir;
		stairNorm[2] = 0;
		stairNorm.normalize();

		Eigen::Vector3f tempDir;
		tempDir << 0,0,1;

		Eigen::Vector3f widthDir;
		widthDir = stairNorm.cross(tempDir);

		widthDir.normalize();

		Eigen::Vector3f stairBegin = stairCoefficients.pos;


		if(stairCoefficients.anchPoint == 1)
		{
			stairBegin[0] += widthDir[0] * stairCoefficients.width;
			stairBegin[1] += widthDir[1] * stairCoefficients.width;
		}
		if(stairCoefficients.anchPoint == 2)
		{
			stairBegin[0] += widthDir[0] * stairCoefficients.width * 0.5;
			stairBegin[1] += widthDir[1] * stairCoefficients.width * 0.5;
		}

		for(int step = stairCoefficients.stairOffset; step < stairCoefficients.stairCount + stairCoefficients.stairOffset; step++)
		{


			Eigen::Vector3f stepPos;
			stepPos = stairBegin + step * stairCoefficients.dir;


			// Add the stair risers ///
			{
				  // Create cell data
				  vtkSmartPointer<vtkFloatArray> cellData = vtkSmartPointer<vtkFloatArray>::New();
				  for (int i = 0; i < 1; i++)
				  {
					  cellData->InsertNextValue(i + 1);
				  }

				  // Create a lookup table to map cell data to colors
				  vtkSmartPointer<vtkLookupTable> lut = vtkSmartPointer<vtkLookupTable>::New();
				  int tableSize = std::max(1, 1);
				  lut->SetNumberOfTableValues(tableSize);
				  lut->Build();

				  // Fill in a few known colors, the rest will be generated if needed
				  lut->SetTableValue(0, 1.0000 - 0.1 * stairSol, 0, 0, 0.5); // Tomato


				vtkSmartPointer<vtkPlaneSource> planeSource = vtkSmartPointer<vtkPlaneSource>::New();
				planeSource->SetOrigin(stepPos[0], stepPos[1], stepPos[2] );

				planeSource->SetPoint1(stepPos[0] - widthDir[0] * stairCoefficients.width, stepPos[1] - widthDir[1] * stairCoefficients.width, stepPos[2] );
				planeSource->SetPoint2(stepPos[0], stepPos[1], stepPos[2] - stairCoefficients.dir[2]);

				planeSource->Update();

				planeSource->GetOutput()->GetCellData()->SetScalars(cellData);

				vtkPolyData* plane = planeSource->GetOutput();


				// Create a mapper and actor
				vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();

				mapper->SetInputData(plane);
					mapper->SetScalarRange(0, 1);
					mapper->SetLookupTable(lut);

				vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
				actor->SetMapper(mapper);

				viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->AddActor(actor);
				vtkPointVec.push(actor);
			}
			     // Add stair treads
			{
				  // Create cell data
				  vtkSmartPointer<vtkFloatArray> cellData = vtkSmartPointer<vtkFloatArray>::New();
				  for (int i = 0; i < 1; i++)
				  {
					  cellData->InsertNextValue(i + 1);
				  }

				  // Create a lookup table to map cell data to colors
				  vtkSmartPointer<vtkLookupTable> lut = vtkSmartPointer<vtkLookupTable>::New();
				  int tableSize = std::max(1, 1);
				  lut->SetNumberOfTableValues(tableSize);
				  lut->Build();

				  // Fill in a few known colors, the rest will be generated if needed
				  lut->SetTableValue(0, 0, 0, 1 - 0.1 * stairSol, 0.5); // Blueish

				vtkSmartPointer<vtkPlaneSource> planeSource = vtkSmartPointer<vtkPlaneSource>::New();
				planeSource->SetOrigin(stepPos[0], stepPos[1], stepPos[2] );

				planeSource->SetPoint1(stepPos[0] - widthDir[0] * stairCoefficients.width, stepPos[1] - widthDir[1] * stairCoefficients.width, stepPos[2] );
				planeSource->SetPoint2(stepPos[0] + coeffDir[0], stepPos[1] + coeffDir[1], stepPos[2] );

				planeSource->Update();

				planeSource->GetOutput()->GetCellData()->SetScalars(cellData);

				vtkPolyData* plane = planeSource->GetOutput();


				// Create a mapper and actor
				vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New();

				mapper->SetInputData(plane);
					mapper->SetScalarRange(0, 1);
					mapper->SetLookupTable(lut);

				vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
				actor->SetMapper(mapper);

				viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->AddActor(actor);
				vtkPointVec.push(actor);
			}

		}
	}
}


void PCLViewer::completeRun()
{
    double preAS = pcl::getTime();
    preanalysis();
    double preAE = pcl::getTime();
    std::cout<<"Preanalysis took: "<<preAE-preAS<<std::endl;
    int mode = ui->comboBox_recInputMode->currentIndex();

    regSeg.clear();
    double segS = pcl::getTime();
    if(mode == 0)
    {
        regionGrowingButtonPressed();
        psProc.setInputRegions(regSeg);
    }
    if(mode == 1)
    {
        voxelSacButtonPressed();
        psProc.setInputRegions(regSeg);
    }
    if(mode ==2)
    {
        splitMergeButtonPressed();
        psProc.setInputRegions(regSeg);
    }

    double segE = pcl::getTime();
    std::cout<<"Segmentation took: "<<segE-segS<<std::endl;

    double pfS = pcl::getTime();
    Eigen::Vector2f psWidth;
    psWidth[0] = ui ->doubleSpinBox_psScWidthMin->value();
    psWidth[1] = ui ->doubleSpinBox_psScWidthMax->value();

    Eigen::Vector2f psHeight;
    psHeight[0] = ui ->doubleSpinBox_psScHeightMin->value();
    psHeight[1] = ui ->doubleSpinBox_psScHeightMax->value();

    Eigen::Vector2f psDepth;
    psDepth[0] = ui ->doubleSpinBox_psScDepthMin->value();
    psDepth[1] = ui ->doubleSpinBox_psScDepthMax->value();


    psProc.setAngleMargin(ui ->doubleSpinBox_psScMarg->value());
    psProc.setWidthReq(psWidth);
    psProc.setRiserHeight(psHeight);
    psProc.setTreadDepth(psDepth);

    stairTreads.clear();
    stairRises.clear();
    psProc.filterSc(stairTreads, stairRises);

    double pfE = pcl::getTime();
    std::cout<<"Plane filter took: "<<pfE-pfS<<std::endl;

    std::cout<<"Stair Treads:"<<stairTreads.size()<<std::endl;
    std::cout<<"Stair Rises:"<<stairRises.size()<<std::endl;

    double refS = pcl::getTime();
    refine();
    double refE = pcl::getTime();
    std::cout<<"Refinement took: "<<refE-refS<<std::endl;
    std::cout<<"Total time  took: "<<refE-preAS<<std::endl<<std::endl;
}

void PCLViewer::psShow()
{
	psGo(1);
	PointCloudC planeFinderCloud;
	size_t nRises = stairRises.size();
	size_t nTreads = stairTreads.size();
	std::vector<size_t> riseOffsets(nRises + 1, 0);
	for(size_t regID = 0; regID < nRises; regID++)
		riseOffsets[regID + 1] = riseOffsets[regID] + stairRises.at(regID).segmentCloud.size();
	std::vector<size_t> treadOffsets(nTreads + 1, 0);
	for(size_t regID = 0; regID < nTreads; regID++)
		treadOffsets[regID + 1] = treadOffsets[regID] + stairTreads.at(regID).segmentCloud.size();

	size_t riseTotal = riseOffsets[nRises];
	size_t treadTotal = treadOffsets[nTreads];
	planeFinderCloud.resize(riseTotal + treadTotal);

#pragma omp parallel for num_threads(g_num_threads)
	for(size_t regID = 0; regID < nRises; regID++)
	{
		size_t base = riseOffsets[regID];
		for(size_t pointID = 0; pointID < stairRises.at(regID).segmentCloud.size(); pointID++)
		{
			PointTC colPoint;
			colPoint.x = stairRises.at(regID).segmentCloud.at(pointID).x;
			colPoint.y = stairRises.at(regID).segmentCloud.at(pointID).y;
			colPoint.z = stairRises.at(regID).segmentCloud.at(pointID).z;
			colPoint.r = 255;
			colPoint.g = 0;
			colPoint.b = 0;
			planeFinderCloud.points[base + pointID] = colPoint;
		}
	}

#pragma omp parallel for num_threads(g_num_threads)
	for(size_t regID = 0; regID < nTreads; regID++)
	{
		size_t base = riseTotal + treadOffsets[regID];
		for(size_t pointID = 0; pointID < stairTreads.at(regID).segmentCloud.size(); pointID++)
		{
			PointTC colPoint;
			colPoint.x = stairTreads.at(regID).segmentCloud.at(pointID).x;
			colPoint.y = stairTreads.at(regID).segmentCloud.at(pointID).y;
			colPoint.z = stairTreads.at(regID).segmentCloud.at(pointID).z;
			colPoint.r = 0;
			colPoint.g = 0;
			colPoint.b = 255;
			planeFinderCloud.points[base + pointID] = colPoint;
		}
	}
	filterNorMap = planeFinderCloud;
    filterRegMap = planeFinderCloud;
    showFilterRegMap();

	  unmarkButtons();
	  ui->pushButton_psShowBoth->setStyleSheet("background-color: lightblue");
}

void PCLViewer::unmarkButtons()
{
	  ui->pushButton_showOrig->setStyleSheet("background-color: none");
	  ui->pushButton_PREregMap->setStyleSheet("background-color: none");
	  ui->pushButton_PREnorMap->setStyleSheet("background-color: none");
	  ui->pushButton_rgRegMap->setStyleSheet("background-color: none");
	  ui->pushButton_rgNorMap->setStyleSheet("background-color: none");
	  ui->pushButton_psShowBoth->setStyleSheet("background-color: none");
	  ui->pushButton_drawAllSol->setStyleSheet("background-color: none");
	  ui->pushButton_showStairsOnly->setStyleSheet("background-color: none");
	  ui->pushButton_saveStairsOnly->setStyleSheet("background-color: none");
	  ui->pushButton_showGround->setStyleSheet("background-color: none");
	  ui->pushButton_showTraversable->setStyleSheet("background-color: none");
	  ui->pushButton_saveTraversable->setStyleSheet("background-color: none");
}

void PCLViewer::psGo(int method)
{

	psProc.setInputRegions(regSeg);


    Eigen::Vector2f psWidth;
    psWidth[0] = ui ->doubleSpinBox_psScWidthMin->value();
    psWidth[1] = ui ->doubleSpinBox_psScWidthMax->value();

    Eigen::Vector2f psHeight;
    psHeight[0] = ui ->doubleSpinBox_psScHeightMin->value();
    psHeight[1] = ui ->doubleSpinBox_psScHeightMax->value();

    Eigen::Vector2f psDepth;
    psDepth[0] = ui ->doubleSpinBox_psScDepthMin->value();
    psDepth[1] = ui ->doubleSpinBox_psScDepthMax->value();


    psProc.setAngleMargin(ui ->doubleSpinBox_psScMarg->value());
    psProc.setWidthReq(psWidth);
    psProc.setRiserHeight(psHeight);
    psProc.setTreadDepth(psDepth);


    psProc.filterSc(stairTreads,stairRises);
    if(method == 0)
    {
        activeRegion=stairTreads;
        filterRegMap = stairTreads.getColoredCloud();
        filterNorMap = stairTreads.getNormalMap();
    }
    else
    {
        activeRegion=stairRises;
        filterRegMap = stairRises.getColoredCloud();
        filterNorMap = stairRises.getNormalMap();
    }
    showFilterRegMap();
}


void PCLViewer::showFilterRegMap()
{
	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
    *activeCloud=filterRegMap;
    filterCloud();

	  unmarkButtons();
	  ui->pushButton_showOrig->setStyleSheet("background-color: lightblue");
}

void PCLViewer::showStairsOnly()
{
	unmarkButtons();
	ui->pushButton_showStairsOnly->setStyleSheet("background-color: lightblue");

	// Build the stair-parts-only cloud (rise = red, tread = blue, rail = green)
	stairsOnlyCloud.clear();
	for(int stairCoeffIdx = 0; stairCoeffIdx < detectedStairs.size(); stairCoeffIdx++)
		stairsOnlyCloud += detectedStairs.getColoredParts(stairCoeffIdx, ui->checkBox_includeRail->isChecked());

	*activeCloud = stairsOnlyCloud;

	// Show only the stairs: hide the floor and grey background for this view
	bool prevFloorVisible = floorVisible;
	bool prevShowBackground = showBackground;
	floorVisible = false;
	showBackground = false;
	filterCloud();
	floorVisible = prevFloorVisible;
	showBackground = prevShowBackground;
}

void PCLViewer::saveStairsOnly()
{
	stairsOnlyCloud.clear();
	for(int stairCoeffIdx = 0; stairCoeffIdx < detectedStairs.size(); stairCoeffIdx++)
		stairsOnlyCloud += detectedStairs.getColoredParts(stairCoeffIdx, ui->checkBox_includeRail->isChecked());

	if(stairsOnlyCloud.empty())
	{
		PCL_WARN("No stair parts to save.\n");
		return;
	}

	QString filename = QFileDialog::getSaveFileName (this, tr ("Save Stairs PCD"), ".", tr ("Point cloud data (*.pcd)"));
	if(filename.isEmpty())
		return;

	std::string saveName = filename.toStdString();
	if(saveName.find(".pcd") == std::string::npos)
		saveName += ".pcd";

	int return_status = pcl::io::savePCDFileBinary (saveName, stairsOnlyCloud);
	if(return_status == 0)
		PCL_INFO("Saved stair parts (%d points) to %s\n", static_cast<int>(stairsOnlyCloud.size()), saveName.c_str ());
	else
		PCL_ERROR("Error saving stair parts to %s\n", saveName.c_str ());
}

// Refines clicked Z positions into floor heights: slice +-0.3 m around each
// candidate, fit a plane with RANSAC, keep horizontal planes (|n_z| >= 0.9)
// with enough inliers and average the inlier Z. Near-duplicates (< 0.1 m apart)
// are merged. Same parameters as the reference script (1.py).
static std::vector<double> refineFloorZ(const PointCloudT::Ptr &cloud,
                                        const std::vector<double> &roughZ,
                                        double zTolerance = 0.3)
{
	std::vector<double> finalZ;
	for(size_t candIdx = 0; candIdx < roughZ.size(); candIdx++)
	{
		const double z0 = roughZ[candIdx];

		PointCloudT::Ptr slice(new PointCloudT);
		slice->reserve(cloud->size() / 8);
		for(size_t i = 0; i < cloud->size(); i++)
		{
			const double dz = cloud->points[i].z - z0;
			if(dz >= -zTolerance && dz <= zTolerance)
				slice->push_back(cloud->points[i]);
		}
		if(slice->size() < 50)
			continue;

		pcl::SACSegmentation<PointT> seg;
		seg.setModelType(pcl::SACMODEL_PLANE);
		seg.setMethodType(pcl::SAC_RANSAC);
		seg.setDistanceThreshold(0.05);
		seg.setMaxIterations(1000);
		seg.setInputCloud(slice);

		pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
		pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
		seg.segment(*inliers, *coefficients);

		if(inliers->indices.empty() || coefficients->values.size() < 4)
			continue;

		Eigen::Vector3f normal(coefficients->values[0], coefficients->values[1], coefficients->values[2]);
		if(normal.norm() < 1e-6f || std::fabs(normal.normalized()[2]) < 0.9f)
			continue;
		if(inliers->indices.size() < 20)
			continue;

		double meanZ = 0.0;
		for(size_t j = 0; j < inliers->indices.size(); j++)
			meanZ += slice->points[inliers->indices[j]].z;
		meanZ /= inliers->indices.size();
		finalZ.push_back(meanZ);
	}

	std::sort(finalZ.begin(), finalZ.end());
	std::vector<double> merged;
	for(size_t i = 0; i < finalZ.size(); i++)
	{
		if(merged.empty() || std::fabs(finalZ[i] - merged.back()) > 0.1)
			merged.push_back(finalZ[i]);
		else
			merged.back() = 0.5 * (merged.back() + finalZ[i]);
	}
	return merged;
}

void PCLViewer::extractFloors()
{
	if(!mainCloud || mainCloud->empty())
	{
		PCL_WARN("No point cloud loaded.\n");
		return;
	}

	// Z histogram with 0.1 m bins + 3-bin moving average (as in the reference script).
	const double binSize = 0.1;
	float zMin = FLT_MAX, zMax = -FLT_MAX;
	for(size_t i = 0; i < mainCloud->size(); i++)
	{
		const float z = mainCloud->points[i].z;
		if(z < zMin) zMin = z;
		if(z > zMax) zMax = z;
	}
	if(zMax <= zMin)
	{
		PCL_WARN("Cloud has no Z extent, cannot build a histogram.\n");
		return;
	}

	const int nBins = std::max(1, static_cast<int>(std::ceil((zMax - zMin) / binSize - 1e-9)));
	std::vector<double> centers(nBins), rawHist(nBins, 0.0), smoothHist(nBins, 0.0);
	for(int i = 0; i < nBins; i++)
		centers[i] = zMin + (i + 0.5) * binSize;

	for(size_t i = 0; i < mainCloud->size(); i++)
	{
		int bin = static_cast<int>((mainCloud->points[i].z - zMin) / binSize);
		if(bin < 0) bin = 0;
		if(bin >= nBins) bin = nBins - 1;
		rawHist[bin] += 1.0;
	}
	for(int i = 0; i < nBins; i++)
		smoothHist[i] = (rawHist[i]
		                 + (i > 0 ? rawHist[i - 1] : 0.0)
		                 + (i + 1 < nBins ? rawHist[i + 1] : 0.0)) / 3.0;

	PCL_INFO("Z histogram: %d bins (%.2f .. %.2f m). Pick the peaks in the dialog.\n",
			 nBins, static_cast<double>(zMin), static_cast<double>(zMax));

	PointCloudT::Ptr src = mainCloud;
	FloorSelectDialog dialog(centers, rawHist, smoothHist,
	                         [src](const std::vector<double> &clicked) { return refineFloorZ(src, clicked); },
	                         this);
	dialog.exec();
}

void PCLViewer::extractGround()
{
	groundCloud.clear();
	// Fresh extraction also resets any box-based edits of the stair parts, so the
	// ground and stairs always reset together.
	stairsPartCloud.clear();

	// Parse the comma-separated floor Z heights from the line edit.
	std::vector<float> heights;
	QStringList parts = ui->lineEdit_groundHeights->text().split(',');
	for(QString s : parts)
	{
		s = s.trimmed();
		if(s.isEmpty())
			continue;
		bool ok = false;
		float h = s.toFloat(&ok);
		if(ok)
			heights.push_back(h);
	}
	if(heights.empty())
		heights.push_back(0.0f);

	const float tol = static_cast<float>(ui->doubleSpinBox_groundTol->value());
	const float normAngleDeg = static_cast<float>(ui->doubleSpinBox_groundNormAngle->value());
	const float cosNormAngle = std::cos(normAngleDeg * M_PI / 180.0f);
	const float minArea = static_cast<float>(ui->doubleSpinBox_groundMinArea->value());
	const float minDensity = static_cast<float>(ui->doubleSpinBox_groundMinDensity->value());

	const int n = static_cast<int>(prepCloud->size());
	const bool haveNormals = (prepNomalCloud->size() == prepCloud->size());

	// Pass 1: Z-threshold + upward-normal constraint.
	//   Ground/platform points lie in a floor Z band AND face upward (normal near +-z),
	//   which rejects walls/columns/vertical surfaces captured at the same Z.
	std::vector<char> keep(n, 0);
#pragma omp parallel for num_threads(g_num_threads)
	for(int i = 0; i < n; i++)
	{
		const PointT& p = prepCloud->points[i];
		if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			continue;

		bool inBand = false;
		for(float h : heights)
		{
			if(p.z >= h - tol && p.z <= h + tol)
			{
				inBand = true;
				break;
			}
		}
		if(!inBand)
			continue;

		if(haveNormals)
		{
			const Normal& nm = prepNomalCloud->points[i];
			if(!std::isfinite(nm.normal_x) || !std::isfinite(nm.normal_y) || !std::isfinite(nm.normal_z))
				continue;
			if(std::fabs(nm.normal_z) < cosNormAngle)
				continue;
		}

		keep[i] = 1;
	}

	// Pass 2 (optional): density filter — drop points in low-density grid cells
	//   (removes scattered noise points left behind by the Z + normal passes).
	if(minDensity > 0.0f)
	{
		const float cellSize = 0.2f;
		const float invCell = 1.0f / cellSize;
		int minPerCell = static_cast<int>(std::ceil(minDensity * cellSize * cellSize));
		if(minPerCell < 1)
			minPerCell = 1;

		float minX = 1e30f, minY = 1e30f, maxX = -1e30f, maxY = -1e30f;
		for(int i = 0; i < n; i++)
		{
			if(!keep[i])
				continue;
			const PointT& p = prepCloud->points[i];
			if(p.x < minX) minX = p.x;
			if(p.x > maxX) maxX = p.x;
			if(p.y < minY) minY = p.y;
			if(p.y > maxY) maxY = p.y;
		}

		const int cols = static_cast<int>((maxX - minX) * invCell) + 2;
		const int rows = static_cast<int>((maxY - minY) * invCell) + 2;
		if(cols > 0 && rows > 0 && cols < 100000 && rows < 100000)
		{
			std::vector<int> cellCount(cols * rows, 0);
			for(int i = 0; i < n; i++)
			{
				if(!keep[i])
					continue;
				const PointT& p = prepCloud->points[i];
				int cx = static_cast<int>((p.x - minX) * invCell);
				int cy = static_cast<int>((p.y - minY) * invCell);
				if(cx < 0) cx = 0;
				if(cx >= cols) cx = cols - 1;
				if(cy < 0) cy = 0;
				if(cy >= rows) cy = rows - 1;
				cellCount[cy * cols + cx]++;
			}
			for(int i = 0; i < n; i++)
			{
				if(!keep[i])
					continue;
				const PointT& p = prepCloud->points[i];
				int cx = static_cast<int>((p.x - minX) * invCell);
				int cy = static_cast<int>((p.y - minY) * invCell);
				if(cx < 0) cx = 0;
				if(cx >= cols) cx = cols - 1;
				if(cy < 0) cy = 0;
				if(cy >= rows) cy = rows - 1;
				if(cellCount[cy * cols + cx] < minPerCell)
					keep[i] = 0;
			}
		}
	}

	// Pass 3 (optional): 2D connected-component min-area filter to drop isolated clutter.
	if(minArea > 0.0f)
	{
		const float cellSize = 0.2f;
		const float invCell = 1.0f / cellSize;
		int minCells = static_cast<int>(std::ceil(minArea * invCell * invCell));
		if(minCells < 1)
			minCells = 1;

		float minX = 1e30f, minY = 1e30f, maxX = -1e30f, maxY = -1e30f;
		for(int i = 0; i < n; i++)
		{
			if(!keep[i])
				continue;
			const PointT& p = prepCloud->points[i];
			if(p.x < minX) minX = p.x;
			if(p.x > maxX) maxX = p.x;
			if(p.y < minY) minY = p.y;
			if(p.y > maxY) maxY = p.y;
		}

		const int cols = static_cast<int>((maxX - minX) * invCell) + 2;
		const int rows = static_cast<int>((maxY - minY) * invCell) + 2;
		if(cols > 0 && rows > 0 && cols < 100000 && rows < 100000)
		{
			const int totalCells = cols * rows;
			std::vector<int> cellIds(n, -1);
			std::vector<char> cellUsed(totalCells, 0);
			for(int i = 0; i < n; i++)
			{
				if(!keep[i])
					continue;
				const PointT& p = prepCloud->points[i];
				int cx = static_cast<int>((p.x - minX) * invCell);
				int cy = static_cast<int>((p.y - minY) * invCell);
				if(cx < 0) cx = 0;
				if(cx >= cols) cx = cols - 1;
				if(cy < 0) cy = 0;
				if(cy >= rows) cy = rows - 1;
				int id = cy * cols + cx;
				cellIds[i] = id;
				cellUsed[id] = 1;
			}

			std::vector<int> cellComp(totalCells, -1);
			std::vector<int> compSize;
			std::vector<int> stack;
			for(int c = 0; c < totalCells; c++)
			{
				if(!cellUsed[c] || cellComp[c] != -1)
					continue;
				int compId = static_cast<int>(compSize.size());
				compSize.push_back(0);
				stack.clear();
				stack.push_back(c);
				cellComp[c] = compId;
				while(!stack.empty())
				{
					int cur = stack.back();
					stack.pop_back();
					compSize[compId]++;
					int cx = cur % cols;
					int cy = cur / cols;
					for(int dy = -1; dy <= 1; dy++)
					{
						for(int dx = -1; dx <= 1; dx++)
						{
							if(dx == 0 && dy == 0)
								continue;
							int nx = cx + dx;
							int ny = cy + dy;
							if(nx < 0 || nx >= cols || ny < 0 || ny >= rows)
								continue;
							int nid = ny * cols + nx;
							if(cellUsed[nid] && cellComp[nid] == -1)
							{
								cellComp[nid] = compId;
								stack.push_back(nid);
							}
						}
					}
				}
			}

			std::vector<char> compKeep(compSize.size(), 0);
			for(size_t k = 0; k < compSize.size(); k++)
				if(compSize[k] >= minCells)
					compKeep[k] = 1;

			for(int i = 0; i < n; i++)
			{
				if(!keep[i])
					continue;
				int id = cellIds[i];
				if(id < 0 || id >= totalCells)
					continue;
				int cid = cellComp[id];
				if(cid < 0 || !compKeep[cid])
					keep[i] = 0;
			}
		}
	}

	// Pass 4: collect the surviving points.
	groundCloud.reserve(n);
	for(int i = 0; i < n; i++)
		if(keep[i])
			groundCloud.push_back(prepCloud->points[i]);

	PCL_INFO("Ground extraction: %d points (tol %.3f m, normal <= %.1f deg, min area %.2f m^2, min density %.0f pts/m^2)\n",
			 static_cast<int>(groundCloud.size()), tol, normAngleDeg, minArea, minDensity);
}

void PCLViewer::buildTraversable()
{
	// Cache the stair parts once so the box tool can edit them (remove noise) without
	// touching detectedStairs itself. Rebuild when the rail toggle changes.
	bool wantRail = ui->checkBox_includeRail->isChecked();
	if(stairsPartCloud.empty() || stairsPartCloudWithRail != wantRail)
	{
		stairsPartCloud.clear();
		for(int stairCoeffIdx = 0; stairCoeffIdx < detectedStairs.size(); stairCoeffIdx++)
			stairsPartCloud += detectedStairs.getColoredParts(stairCoeffIdx, wantRail);
		stairsPartCloudWithRail = wantRail;
	}

	traversableCloud.clear();
	traversableCloud.reserve(groundCloud.size() + stairsPartCloud.size());

	// Ground first (grey), then stairs (rise red / tread blue / rail green).
	for(const auto& p : groundCloud.points)
	{
		PointTC c;
		c.x = p.x;
		c.y = p.y;
		c.z = p.z;
		c.r = 128;
		c.g = 128;
		c.b = 128;
		traversableCloud.push_back(c);
	}
	traversableCloud += stairsPartCloud;
}

void PCLViewer::showGround()
{
	unmarkButtons();
	ui->pushButton_showGround->setStyleSheet("background-color: lightblue");

	extractGround();

	PointCloudC groundColored;
	groundColored.resize(groundCloud.size());
	for(size_t pointCounter = 0; pointCounter < groundCloud.size(); pointCounter++)
	{
		PointTC c;
		c.x = groundCloud.points[pointCounter].x;
		c.y = groundCloud.points[pointCounter].y;
		c.z = groundCloud.points[pointCounter].z;
		c.r = 128;
		c.g = 128;
		c.b = 128;
		groundColored.points[pointCounter] = c;
	}
	*activeCloud = groundColored;

	// Show only the ground: hide floor and grey background for this view.
	bool prevFloorVisible = floorVisible;
	bool prevShowBackground = showBackground;
	floorVisible = false;
	showBackground = false;
	filterCloud();
	floorVisible = prevFloorVisible;
	showBackground = prevShowBackground;
}

void PCLViewer::showTraversable()
{
	unmarkButtons();
	ui->pushButton_showTraversable->setStyleSheet("background-color: lightblue");

	extractGround();
	buildTraversable();
	*activeCloud = traversableCloud;

	bool prevFloorVisible = floorVisible;
	bool prevShowBackground = showBackground;
	floorVisible = false;
	showBackground = false;
	filterCloud();
	floorVisible = prevFloorVisible;
	showBackground = prevShowBackground;
}

void PCLViewer::saveTraversable()
{
	// Reuse the current groundCloud (which may already be box-cleaned); extract only if empty.
	if(groundCloud.empty())
		extractGround();

	buildTraversable();

	if(traversableCloud.empty())
	{
		PCL_WARN("No traversable region (ground + stairs) to save.\n");
		return;
	}

	QString filename = QFileDialog::getSaveFileName (this, tr ("Save Traversable PCD"), ".", tr ("Point cloud data (*.pcd)"));
	if(filename.isEmpty())
		return;

	std::string saveName = filename.toStdString();
	if(saveName.find(".pcd") == std::string::npos)
		saveName += ".pcd";

	int return_status = pcl::io::savePCDFileBinary (saveName, traversableCloud);
	if(return_status == 0)
		PCL_INFO("Saved traversable region (%d points) to %s\n", static_cast<int>(traversableCloud.size()), saveName.c_str ());
	else
		PCL_ERROR("Error saving traversable region to %s\n", saveName.c_str ());
}

void PCLViewer::toggleShowZ()
{
	vtkRenderer* renderer = viewer->getRenderWindow ()->GetRenderers ()->GetFirstRenderer ();

	if(!showZActive)
	{
		// Lines are anchored on the loaded map.
		PointCloudT::Ptr src = (mainCloud && !mainCloud->empty ()) ? mainCloud : prepCloud;
		if(!src || src->empty ())
		{
			PCL_WARN("No point cloud loaded.\n");
			return;
		}

		Eigen::Vector4f minB, maxB;
		pcl::getMinMax3D (*src, minB, maxB);
		showZCenter = Eigen::Vector2f (0.5f * (minB[0] + maxB[0]), 0.5f * (minB[1] + maxB[1]));
		const float diagXY = std::sqrt ((maxB[0] - minB[0]) * (maxB[0] - minB[0])
		                                + (maxB[1] - minB[1]) * (maxB[1] - minB[1]));
		showZSpan = 0.5f * diagXY + 1.0f;

		// Remember the current camera so it can be restored on the next click.
		showZCameraFile = "/tmp/stairgui_camera.txt";
		viewer->saveCameraParameters (showZCameraFile);

		// Purple lines: one per floor height from the Ground tab's line edit.
		showZLineSources.clear ();
		showZTextActors.clear ();
		showZLineActors.clear ();

		std::vector<float> heights;
		QStringList parts = ui->lineEdit_groundHeights->text ().split (',');
		for(QString s : parts)
		{
			s = s.trimmed ();
			if(s.isEmpty ())
				continue;
			bool ok = false;
			float h = s.toFloat (&ok);
			if(ok)
				heights.push_back (h);
		}
		showZLineHeights = heights;

		char label[32];
		for(size_t i = 0; i < heights.size (); i++)
		{
			vtkSmartPointer<vtkLineSource> lineSource = vtkSmartPointer<vtkLineSource>::New ();
			vtkSmartPointer<vtkPolyDataMapper> mapper = vtkSmartPointer<vtkPolyDataMapper>::New ();
			mapper->SetInputConnection (lineSource->GetOutputPort ());
			vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New ();
			actor->SetMapper (mapper);
			actor->GetProperty ()->SetColor (0.72, 0.52, 0.98);
			actor->GetProperty ()->SetLineWidth (2);
			renderer->AddActor (actor);

			vtkSmartPointer<vtkTextActor> text = vtkSmartPointer<vtkTextActor>::New ();
			std::snprintf (label, sizeof(label), "z = %.2f", heights[i]);
			text->SetInput (label);
			text->GetTextProperty ()->SetColor (0.55, 0.30, 0.85);
			text->GetTextProperty ()->SetFontSize (15);
			text->GetTextProperty ()->BoldOn ();
			renderer->AddActor2D (text);

			showZLineSources.push_back (lineSource);
			showZLineActors.push_back (actor);
			showZTextActors.push_back (text);
		}

		// Green free line, movable with the Up/Down arrow keys.
		showZGreenZ = heights.empty () ? minB[2] : heights.front ();
		showZGreenSource = vtkSmartPointer<vtkLineSource>::New ();
		vtkSmartPointer<vtkPolyDataMapper> greenMapper = vtkSmartPointer<vtkPolyDataMapper>::New ();
		greenMapper->SetInputConnection (showZGreenSource->GetOutputPort ());
		showZGreenActor = vtkSmartPointer<vtkActor>::New ();
		showZGreenActor->SetMapper (greenMapper);
		showZGreenActor->GetProperty ()->SetColor (0.45, 0.95, 0.45);
		showZGreenActor->GetProperty ()->SetLineWidth (2);
		renderer->AddActor (showZGreenActor);

		showZGreenText = vtkSmartPointer<vtkTextActor>::New ();
		showZGreenText->GetTextProperty ()->SetColor (0.10, 0.65, 0.10);
		showZGreenText->GetTextProperty ()->SetFontSize (16);
		showZGreenText->GetTextProperty ()->BoldOn ();
		renderer->AddActor2D (showZGreenText);

		// Keep everything level / horizontal on every render.
		vtkSmartPointer<ZLinesCameraCallback> callback = vtkSmartPointer<ZLinesCameraCallback>::New ();
		callback->SetViewer (this);
		showZObserverTag = renderer->AddObserver (vtkCommand::StartEvent, callback);
		// Keep a reference so the callback lives as long as the mode is on.
		showZCallback = callback;

		showZActive = true;
		showZSelected = -1;
		highlightSelectedZLine ();
		ui->pushButton_showZ->setText (tr ("Hide Z"));
		updateZLines ();
		updateZHighlight ();
	}
	else
	{
		vtkRenderer* zRenderer = viewer->getRenderWindow ()->GetRenderers ()->GetFirstRenderer ();
		zRenderer->RemoveObserver (showZObserverTag);
		showZCallback = NULL;

		for(size_t i = 0; i < showZLineActors.size (); i++)
		{
			zRenderer->RemoveActor (showZLineActors[i]);
			zRenderer->RemoveActor2D (showZTextActors[i]);
		}
		if(showZGreenActor)
			zRenderer->RemoveActor (showZGreenActor);
		if(showZGreenText)
			zRenderer->RemoveActor2D (showZGreenText);

		showZLineSources.clear ();
		showZLineActors.clear ();
		showZTextActors.clear ();
		showZGreenSource = NULL;
		showZGreenActor = NULL;
		showZGreenText = NULL;

		if(viewer->contains ("zHighlight"))
			viewer->removePointCloud ("zHighlight");
		if(viewer->contains ("zSelHighlight"))
			viewer->removePointCloud ("zSelHighlight");

		viewer->loadCameraParameters (showZCameraFile);

		showZActive = false;
		showZSelected = -1;
		ui->pushButton_showZ->setText (tr ("Show Z"));
	}

	ui->qvtkWidget->update ();
}

void PCLViewer::updateZLines()
{
	if(!showZActive || showZUpdating)
		return;

	showZUpdating = true;

	vtkRenderer* renderer = viewer->getRenderWindow ()->GetRenderers ()->GetFirstRenderer ();
	vtkCamera* camera = renderer->GetActiveCamera ();

	// Keep the camera level: the view direction stays in the XY plane (looking
	// horizontally at the map, which keeps lying flat) and Z stays screen-up.
	double pos[3], fp[3];
	camera->GetPosition (pos);
	camera->GetFocalPoint (fp);
	double dx = pos[0] - fp[0], dy = pos[1] - fp[1];
	double horiz = std::sqrt (dx * dx + dy * dy);
	if(horiz < 1e-3)
	{
		// Degenerate (top-down) view: jump to a level side view from -Y.
		const double dist = (showZSpan > 0.0f) ? showZSpan * 2.5 : 10.0;
		camera->SetPosition (fp[0], fp[1] - dist, fp[2]);
	}
	else if(std::fabs (pos[2] - fp[2]) > 1e-9)
	{
		// Level the position into the focal point's horizontal plane.
		camera->SetPosition (fp[0] + dx, fp[1] + dy, fp[2]);
	}
	camera->SetViewUp (0.0, 0.0, 1.0);
	camera->OrthogonalizeViewUp ();

	// Horizontal world direction that appears screen-right for this camera.
	camera->GetPosition (pos);
	camera->GetFocalPoint (fp);
	Eigen::Vector3d dir (fp[0] - pos[0], fp[1] - pos[1], 0.0);
	if(dir.norm () < 1e-9)
		dir = Eigen::Vector3d (0.0, 1.0, 0.0);
	dir.normalize ();
	Eigen::Vector3d right = dir.cross (Eigen::Vector3d (0.0, 0.0, 1.0));
	right.normalize ();

	// Re-orient every line so it crosses the map horizontally, and anchor its
	// label at the line's right end.
	char label[32];
	for(size_t i = 0; i < showZLineSources.size (); i++)
	{
		const float z = showZLineHeights[i];
		showZLineSources[i]->SetPoint1 (showZCenter[0] - right[0] * showZSpan,
		                                showZCenter[1] - right[1] * showZSpan,
		                                z);
		showZLineSources[i]->SetPoint2 (showZCenter[0] + right[0] * showZSpan,
		                                showZCenter[1] + right[1] * showZSpan,
		                                z);

		if(showZTextActors[i])
		{
			renderer->SetWorldPoint (showZCenter[0] + right[0] * showZSpan,
			                         showZCenter[1] + right[1] * showZSpan,
			                         z, 1.0);
			renderer->WorldToDisplay ();
			double* disp = renderer->GetDisplayPoint ();
			showZTextActors[i]->SetDisplayPosition (static_cast<int> (disp[0]) + 8,
			                                        static_cast<int> (disp[1]) - 7);
		}
	}

	// Green movable line + its readout.
	if(showZGreenSource)
	{
		showZGreenSource->SetPoint1 (showZCenter[0] - right[0] * showZSpan,
		                             showZCenter[1] - right[1] * showZSpan,
		                             showZGreenZ);
		showZGreenSource->SetPoint2 (showZCenter[0] + right[0] * showZSpan,
		                             showZCenter[1] + right[1] * showZSpan,
		                             showZGreenZ);

		std::snprintf (label, sizeof(label), "z = %.3f", showZGreenZ);
		showZGreenText->SetInput (label);

		renderer->SetWorldPoint (showZCenter[0] + right[0] * showZSpan,
		                         showZCenter[1] + right[1] * showZSpan,
		                         showZGreenZ, 1.0);
		renderer->WorldToDisplay ();
		double* disp = renderer->GetDisplayPoint ();
		showZGreenText->SetDisplayPosition (static_cast<int> (disp[0]) + 8,
		                                    static_cast<int> (disp[1]) - 7);
	}

	showZUpdating = false;
}

// A click (press + release without dragging) on one of the Z lines selects it
// and centers the view on it, so floor heights and map floors line up clearly.
void PCLViewer::mouseEventOccurred (const pcl::visualization::MouseEvent &event)
{
	if(!showZActive)
		return;

	if(event.getType () == pcl::visualization::MouseEvent::MouseButtonPress
	   && event.getButton () == pcl::visualization::MouseEvent::LeftButton)
	{
		showZPressX = event.getX ();
		showZPressY = event.getY ();
		showZPressValid = true;
	}
	else if(event.getType () == pcl::visualization::MouseEvent::MouseButtonRelease
	        && event.getButton () == pcl::visualization::MouseEvent::LeftButton
	        && showZPressValid)
	{
		showZPressValid = false;
		const int dx = event.getX () - showZPressX;
		const int dy = event.getY () - showZPressY;
		// Only a click in place (not a camera drag) picks a line.
		if(dx * dx + dy * dy <= 9)
			pickZLineAt (event.getX (), event.getY ());
	}
}

void PCLViewer::pickZLineAt (int px, int py)
{
	if(!showZActive)
		return;

	vtkRenderer* renderer = viewer->getRenderWindow ()->GetRenderers ()->GetFirstRenderer ();

	// The lines are horizontal on screen, so picking only compares the vertical
	// distance to each line (projected from its midpoint).
	int best = -1;
	double bestDist = 14.0;

	for(size_t i = 0; i < showZLineSources.size (); i++)
	{
		renderer->SetWorldPoint (showZCenter[0], showZCenter[1], showZLineHeights[i], 1.0);
		renderer->WorldToDisplay ();
		double* disp = renderer->GetDisplayPoint ();
		const double dist = std::fabs (disp[1] - static_cast<double> (py));
		if(dist < bestDist)
		{
			bestDist = dist;
			best = static_cast<int> (i);
		}
	}

	if(showZGreenSource)
	{
		renderer->SetWorldPoint (showZCenter[0], showZCenter[1], showZGreenZ, 1.0);
		renderer->WorldToDisplay ();
		double* disp = renderer->GetDisplayPoint ();
		const double dist = std::fabs (disp[1] - static_cast<double> (py));
		if(dist < bestDist)
		{
			bestDist = dist;
			best = -2;
		}
	}

	if(best == -1)
		return;

	const float targetZ = (best == -2) ? showZGreenZ : showZLineHeights[best];
	showZSelected = best;
	highlightSelectedZLine ();
	updateZHighlight ();

	// Move the focal point onto the selected line's midpoint while keeping the
	// current viewing direction and distance, so the line ends up screen-centred
	// at its exact height (the level-camera clamp follows along).
	vtkCamera* camera = renderer->GetActiveCamera ();
	double pos[3], fp[3];
	camera->GetPosition (pos);
	camera->GetFocalPoint (fp);
	double offX = pos[0] - fp[0], offY = pos[1] - fp[1];
	const double horiz = std::sqrt (offX * offX + offY * offY);
	if(horiz < 1e-6)
	{
		offX = 0.0;
		offY = -1.0;
	}
	else
	{
		offX /= horiz;
		offY /= horiz;
	}
	camera->SetFocalPoint (showZCenter[0], showZCenter[1], targetZ);
	camera->SetPosition (showZCenter[0] + offX * horiz, showZCenter[1] + offY * horiz, targetZ);

	updateZLines ();
	ui->qvtkWidget->update ();
}

void PCLViewer::highlightSelectedZLine()
{
	for(size_t i = 0; i < showZLineActors.size (); i++)
	{
		const bool selected = (showZSelected == static_cast<int> (i));
		showZLineActors[i]->GetProperty ()->SetColor (selected ? 0.58 : 0.72,
		                                             selected ? 0.32 : 0.52,
		                                             selected ? 1.00 : 0.98);
		showZLineActors[i]->GetProperty ()->SetLineWidth (selected ? 4 : 2);
		if(showZTextActors[i])
		{
			showZTextActors[i]->GetTextProperty ()->SetFontSize (selected ? 18 : 15);
			showZTextActors[i]->GetTextProperty ()->SetColor (selected ? 0.45 : 0.55,
			                                                  selected ? 0.20 : 0.30,
			                                                  selected ? 0.90 : 0.85);
		}
	}

	if(showZGreenActor)
	{
		const bool selected = (showZSelected == -2);
		showZGreenActor->GetProperty ()->SetColor (selected ? 0.10 : 0.45,
		                                           selected ? 0.80 : 0.95,
		                                           selected ? 0.10 : 0.45);
		showZGreenActor->GetProperty ()->SetLineWidth (selected ? 4 : 2);
	}
	if(showZGreenText)
	{
		const bool selected = (showZSelected == -2);
		showZGreenText->GetTextProperty ()->SetFontSize (selected ? 19 : 16);
		showZGreenText->GetTextProperty ()->SetColor (selected ? 0.05 : 0.10,
		                                              selected ? 0.55 : 0.65,
		                                              selected ? 0.05 : 0.10);
	}
}

// ------------------------------------------------- cloud config (view only)

// HSV (h in [0,360), s/v in [0,1]) to RGB bytes, for the height color ramp.
static void hsvToRgb (float h, float s, float v,
                      unsigned char &r, unsigned char &g, unsigned char &b)
{
	const int hi = static_cast<int>(h / 60.0f) % 6;
	const float f = h / 60.0f - std::floor (h / 60.0f);
	const float p = v * (1.0f - s);
	const float q = v * (1.0f - s * f);
	const float t = v * (1.0f - s * (1.0f - f));
	float rf = v, gf = v, bf = v;
	switch(hi)
	{
		case 0: rf = v; gf = t; bf = p; break;
		case 1: rf = q; gf = v; bf = p; break;
		case 2: rf = p; gf = v; bf = t; break;
		case 3: rf = p; gf = q; bf = v; break;
		case 4: rf = t; gf = p; bf = v; break;
		default: rf = v; gf = p; bf = q; break;
	}
	r = static_cast<unsigned char>(rf * 255.0f + 0.5f);
	g = static_cast<unsigned char>(gf * 255.0f + 0.5f);
	b = static_cast<unsigned char>(bf * 255.0f + 0.5f);
}

void PCLViewer::applyCloudColorMode (int mode)
{
	cloudColorMode = mode;
	if(!visibleCloud || visibleCloud->empty ())
		return;

	if(mode == 0)
	{
		// Original colors: only restorable while the backup belongs to the
		// current view (otherwise filterCloud() just built the colors itself).
		if(!cloudColorBackupValid || cloudColorBackupVersion != cloudViewVersion)
			return;
		*visibleCloud = cloudColorBackup;
	}
	else
	{
		if(cloudColorBackupValid && cloudColorBackupVersion == cloudViewVersion)
			*visibleCloud = cloudColorBackup;   // undo a previous recoloring
		else
		{
			cloudColorBackup = *visibleCloud;   // first recoloring of this view
			cloudColorBackupVersion = cloudViewVersion;
			cloudColorBackupValid = true;
		}

		if(mode == 3)
		{
			// Height ramp: low Z = blue (240 deg), high Z = red (0 deg)
			float zMin = cloudColorBackup.points.front().z;
			float zMax = zMin;
			for(size_t i = 0; i < cloudColorBackup.size(); i++)
			{
				zMin = std::min (zMin, cloudColorBackup.points[i].z);
				zMax = std::max (zMax, cloudColorBackup.points[i].z);
			}
			const float zRange = (zMax - zMin) > 1e-6f ? (zMax - zMin) : 1.0f;
			for(size_t i = 0; i < visibleCloud->size(); i++)
			{
				const float t = (visibleCloud->points[i].z - zMin) / zRange;
				unsigned char r, g, b;
				hsvToRgb (240.0f * (1.0f - t), 1.0f, 1.0f, r, g, b);
				visibleCloud->points[i].r = r;
				visibleCloud->points[i].g = g;
				visibleCloud->points[i].b = b;
			}
		}
		else
		{
			const unsigned char c = (mode == 1) ? 0 : 255;
			for(size_t i = 0; i < visibleCloud->size(); i++)
			{
				visibleCloud->points[i].r = c;
				visibleCloud->points[i].g = c;
				visibleCloud->points[i].b = c;
			}
		}
	}

	viewer->updatePointCloud (visibleCloud, "cloud");
	ui->qvtkWidget->update ();
}

void PCLViewer::applyCloudOpacity (double value)
{
	cloudOpacity = value;
	if(viewer->contains ("cloud"))
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_OPACITY, value, "cloud");
	ui->qvtkWidget->update ();
}

void PCLViewer::openCloudConfig ()
{
	if(!cloudConfigDialog)
	{
		cloudConfigDialog = new CloudConfigDialog (this);
		connect (cloudConfigDialog, SIGNAL (colorModeChanged (int)),
		         this, SLOT (applyCloudColorMode (int)));
		connect (cloudConfigDialog, SIGNAL (opacityChanged (double)),
		         this, SLOT (applyCloudOpacity (double)));
		connect (cloudConfigDialog, SIGNAL (downsampleChanged (bool, double)),
		         this, SLOT (applyCloudDownsample (bool, double)));
		connect (cloudConfigDialog, SIGNAL (pointSizeChanged (int)),
		         this, SLOT (applyCloudPointSize (int)));
		connect (cloudConfigDialog, SIGNAL (settingsApplied ()),
		         this, SLOT (commitCloudConfig ()));
		connect (cloudConfigDialog, SIGNAL (rejected ()),
		         this, SLOT (revertCloudConfig ()));
	}
	cloudConfigDialog->show ();
	cloudConfigDialog->raise ();
	cloudConfigDialog->activateWindow ();
}

// Display-only voxel downsampling: keeps the first point of every voxel, so the
// original colors survive untouched (no averaging across differently colored
// neighbours). Only what is drawn is reduced — every computation, detection and
// save keeps working on the untouched source cloud.
static const size_t DISPLAY_DOWNSAMPLE_MIN_POINTS = 800000;

template <typename PointTD>
static void downsampleForDisplay (const pcl::PointCloud<PointTD> &src, double leaf,
                                  pcl::PointCloud<PointTD> &dst)
{
	dst.clear ();
	if(leaf <= 0.0 || src.size() <= DISPLAY_DOWNSAMPLE_MIN_POINTS)
	{
		dst = src;
		return;
	}
	const float inv = 1.0f / static_cast<float>(leaf);
	std::unordered_map<int64_t, bool> seen;
	seen.reserve (src.size() / 2 + 1);
	dst.reserve (src.size() / 4 + 1);
	dst.header = src.header;
	dst.is_dense = src.is_dense;
	for(size_t i = 0; i < src.size(); i++)
	{
		const int64_t hx = static_cast<int64_t>(std::floor (src.points[i].x * inv));
		const int64_t hy = static_cast<int64_t>(std::floor (src.points[i].y * inv));
		const int64_t hz = static_cast<int64_t>(std::floor (src.points[i].z * inv));
		const int64_t key = (hx * 73856093LL) ^ (hy * 19349663LL) ^ (hz * 83492791LL);
		if(seen.insert (std::make_pair (key, true)).second)
			dst.points.push_back (src.points[i]);
	}
	dst.width = static_cast<uint32_t>(dst.points.size());
	dst.height = 1;
}

void PCLViewer::applyCloudDownsample (bool enabled, double voxel)
{
	cloudDispDownEnabled = enabled;
	cloudDispDownVoxel = voxel;
	filterCloud ();   // rebuild the displayed cloud from the untouched activeCloud
}

void PCLViewer::applyCloudPointSize (int size)
{
	cloudPointSize = size;
	if(viewer->contains ("cloud"))
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
		                                          size, "cloud");
	if(viewer->contains ("zHighlight"))
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
		                                          size + 3, "zHighlight");
	if(viewer->contains ("zSelHighlight"))
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
		                                          size + 3, "zSelHighlight");
	ui->qvtkWidget->update ();
}

void PCLViewer::commitCloudConfig ()
{
	// OK: the currently previewed (live-applied) settings become the
	// configuration a later Close / Esc reverts to.
	cloudSavedColorMode = cloudColorMode;
	cloudSavedOpacity = cloudOpacity;
	cloudSavedPointSize = cloudPointSize;
	cloudSavedDownEnabled = cloudDispDownEnabled;
	cloudSavedDownVoxel = cloudDispDownVoxel;
}

void PCLViewer::revertCloudConfig ()
{
	const bool unchanged =
		(cloudColorMode == cloudSavedColorMode) &&
		(std::fabs (cloudOpacity - cloudSavedOpacity) < 1e-9) &&
		(cloudPointSize == cloudSavedPointSize) &&
		(cloudDispDownEnabled == cloudSavedDownEnabled) &&
		(std::fabs (cloudDispDownVoxel - cloudSavedDownVoxel) < 1e-9);

	cloudColorMode = cloudSavedColorMode;
	cloudOpacity = cloudSavedOpacity;
	cloudPointSize = cloudSavedPointSize;
	cloudDispDownEnabled = cloudSavedDownEnabled;
	cloudDispDownVoxel = cloudSavedDownVoxel;

	if(cloudConfigDialog)
		cloudConfigDialog->setSettings (cloudColorMode, cloudOpacity,
		                                cloudDispDownEnabled, cloudDispDownVoxel,
		                                cloudPointSize);

	if(unchanged)
	{
		ui->qvtkWidget->update ();
		return;
	}

	// Rebuild from the untouched activeCloud; filterCloud re-applies the color
	// mode, opacity and point size from the (now reverted) members.
	applyCloudDownsample (cloudDispDownEnabled, cloudDispDownVoxel);
	applyCloudColorMode (cloudColorMode);   // mode 0 after a rebuild is a no-op
	applyCloudOpacity (cloudOpacity);
	applyCloudPointSize (cloudPointSize);
}

// Collects the displayed points within tol of the given Z into dst, colored.
static void collectZBand (const PointCloudC::Ptr &src, float z, float tol,
                          unsigned char r, unsigned char g, unsigned char b,
                          PointCloudC::Ptr &dst)
{
	if(!src || src->empty ())
		return;
	dst->reserve (src->size () / 8 + 1);
	for(size_t i = 0; i < src->size (); i++)
	{
		const PointTC &p = src->points[i];
		if(std::fabs (p.z - z) <= tol)
		{
			PointTC q = p;
			q.r = r;
			q.g = g;
			q.b = b;
			dst->points.push_back (q);
		}
	}
	dst->width = static_cast<uint32_t>(dst->points.size ());
	dst->height = 1;
	dst->is_dense = src->is_dense;
}

// Highlights the displayed points sitting at the green free line's height
// (bright red) and, when a purple floor line is selected, the points at that
// line's height (yellow). Pure overlay clouds drawn on top: the displayed
// cloud itself is untouched.
void PCLViewer::updateZHighlight()
{
	if(!showZActive)
		return;

	const float tol = 0.05f;   // matches the green line's default step

	PointCloudC::Ptr greenBand (new PointCloudC);
	if(visibleCloud)
		collectZBand (visibleCloud, showZGreenZ, tol, 255, 0, 0, greenBand);
	if(viewer->contains ("zHighlight"))
		viewer->removePointCloud ("zHighlight");
	if(!greenBand->empty ())
	{
		viewer->addPointCloud (greenBand, "zHighlight");
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
		                                          cloudPointSize + 3, "zHighlight");
	}

	PointCloudC::Ptr selBand (new PointCloudC);
	const int sel = showZSelected;   // >= 0: a purple floor line is selected
	if(visibleCloud && sel >= 0 && sel < static_cast<int>(showZLineHeights.size ()))
		collectZBand (visibleCloud, showZLineHeights[sel], tol, 255, 255, 0, selBand);
	if(viewer->contains ("zSelHighlight"))
		viewer->removePointCloud ("zSelHighlight");
	if(!selBand->empty ())
	{
		viewer->addPointCloud (selBand, "zSelHighlight");
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
		                                          cloudPointSize + 3, "zSelHighlight");
	}
}

void PCLViewer::drawBox()
{
	viewer->removeShape("box");
	viewer->addCube (boxCenter[0] - boxSize[0] * 0.5f, boxCenter[0] + boxSize[0] * 0.5f,
					 boxCenter[1] - boxSize[1] * 0.5f, boxCenter[1] + boxSize[1] * 0.5f,
					 boxCenter[2] - boxSize[2] * 0.5f, boxCenter[2] + boxSize[2] * 0.5f,
					 1.0, 0.0, 0.0, "box");
	viewer->setShapeRenderingProperties (pcl::visualization::PCL_VISUALIZER_REPRESENTATION,
										 pcl::visualization::PCL_VISUALIZER_REPRESENTATION_WIREFRAME, "box");
	viewer->setShapeRenderingProperties (pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 2, "box");
}

void PCLViewer::addBox()
{
	boxSize[0] = static_cast<float>(ui->doubleSpinBox_boxX->value());
	boxSize[1] = static_cast<float>(ui->doubleSpinBox_boxY->value());
	boxSize[2] = static_cast<float>(ui->doubleSpinBox_boxZ->value());
	boxMoveStep = static_cast<float>(ui->doubleSpinBox_boxStep->value());

	if(!boxActive)
	{
		// Start the box at the centroid of the loaded cloud so it is visible right away.
		boxCenter = Eigen::Vector3f::Zero ();
		if(prepCloud && !prepCloud->empty())
		{
			Eigen::Vector4f centroid;
			pcl::compute3DCentroid (*prepCloud, centroid);
			boxCenter = centroid.head<3>();
		}
	}

	boxActive = true;
	drawBox();
	ui->qvtkWidget->update ();
}

void PCLViewer::keyboardEventOccurred (const pcl::visualization::KeyboardEvent &event)
{
	if(!event.keyDown())
		return;

	// While the Z level gauge is shown, the arrow keys move the green free line
	// (Shift = fine steps) and take precedence over the box controls.
	if(showZActive)
	{
		std::string keyZ = event.getKeySym();
		if(keyZ == "Up" || keyZ == "Down")
		{
			float dz = (keyZ == "Up" ? 1.0f : -1.0f)
			           * (event.isShiftPressed () ? showZGreenStep * 0.2f : showZGreenStep);
			showZGreenZ += dz;
			updateZLines ();
			updateZHighlight ();
			ui->qvtkWidget->update ();
			return;
		}
	}

	if(!boxActive)
		return;

	std::string key = event.getKeySym();
	float step = boxMoveStep;

	if(key == "w" || key == "W")
	{
		boxCenter[0] += step;
		// Undo PCL's built-in 'w' = wireframe toggle so the cloud stays rendered as points.
		viewer->setRepresentationToPointsForAllActors ();
	}
	else if(key == "s" || key == "S")
	{
		boxCenter[0] -= step;
		viewer->setRepresentationToPointsForAllActors ();
	}
	else if(key == "a" || key == "A")
		boxCenter[1] -= step;
	else if(key == "d" || key == "D")
		boxCenter[1] += step;
	else if(key == "Up")
		boxCenter[2] += step;
	else if(key == "Down")
		boxCenter[2] -= step;
	else
		return;

	drawBox();
	ui->qvtkWidget->update ();
}

void PCLViewer::removePointsInBox()
{
	if(!boxActive)
	{
		PCL_WARN("No box added yet. Click 'Add Box' first.\n");
		return;
	}

	// The ground points (grey) are edited directly; the original PCD and detectedStairs
	// are never modified. The stair-part copy can optionally be cleaned as well.
	if(groundCloud.empty())
		extractGround();

	float minX = boxCenter[0] - boxSize[0] * 0.5f, maxX = boxCenter[0] + boxSize[0] * 0.5f;
	float minY = boxCenter[1] - boxSize[1] * 0.5f, maxY = boxCenter[1] + boxSize[1] * 0.5f;
	float minZ = boxCenter[2] - boxSize[2] * 0.5f, maxZ = boxCenter[2] + boxSize[2] * 0.5f;

	PointCloudT kept;
	kept.reserve(groundCloud.size());
	for(size_t i = 0; i < groundCloud.size(); i++)
	{
		const PointT& p = groundCloud.points[i];
		if(p.x < minX || p.x > maxX || p.y < minY || p.y > maxY || p.z < minZ || p.z > maxZ)
			kept.push_back(p);
	}

	int removedGround = static_cast<int>(groundCloud.size()) - static_cast<int>(kept.size());
	groundCloud = kept;

	// Optionally clean the stair parts (rise/tread/rail) with the same box.
	int removedStairs = 0;
	if(ui->checkBox_boxRemoveStairs->isChecked())
	{
		bool wantRail = ui->checkBox_includeRail->isChecked();
		if(stairsPartCloud.empty() || stairsPartCloudWithRail != wantRail)
		{
			// Populate the editable stair copy before filtering it.
			stairsPartCloud.clear();
			for(int stairCoeffIdx = 0; stairCoeffIdx < detectedStairs.size(); stairCoeffIdx++)
				stairsPartCloud += detectedStairs.getColoredParts(stairCoeffIdx, wantRail);
			stairsPartCloudWithRail = wantRail;
		}

		PointCloudC keptStairs;
		keptStairs.reserve(stairsPartCloud.size());
		for(size_t i = 0; i < stairsPartCloud.size(); i++)
		{
			const PointTC& p = stairsPartCloud.points[i];
			if(p.x < minX || p.x > maxX || p.y < minY || p.y > maxY || p.z < minZ || p.z > maxZ)
				keptStairs.push_back(p);
		}
		removedStairs = static_cast<int>(stairsPartCloud.size()) - static_cast<int>(keptStairs.size());
		stairsPartCloud = keptStairs;
	}

	// Rebuild the traversable region (ground + stairs) and show it.
	buildTraversable();
	*activeCloud = traversableCloud;

	bool prevFloorVisible = floorVisible;
	bool prevShowBackground = showBackground;
	floorVisible = false;
	showBackground = false;
	filterCloud();
	floorVisible = prevFloorVisible;
	showBackground = prevShowBackground;

	if(removedStairs > 0)
		PCL_INFO("Removed %d ground and %d stair points inside the box (%d ground, %d stair points remain).\n",
				 removedGround, removedStairs,
				 static_cast<int>(groundCloud.size()), static_cast<int>(stairsPartCloud.size()));
	else
		PCL_INFO("Removed %d ground points inside the box (%d ground points remain).\n",
				 removedGround, static_cast<int>(groundCloud.size()));
}

void PCLViewer::saveBoxResult()
{
	if(activeCloud->empty())
	{
		PCL_WARN("Nothing to save.\n");
		return;
	}

	QString filename = QFileDialog::getSaveFileName (this, tr ("Save Result PCD"), ".", tr ("Point cloud data (*.pcd)"));
	if(filename.isEmpty())
		return;

	std::string saveName = filename.toStdString();
	if(saveName.find(".pcd") == std::string::npos)
		saveName += ".pcd";

	int return_status = pcl::io::savePCDFileBinary (saveName, *activeCloud);
	if(return_status == 0)
		PCL_INFO("Saved %d points to %s\n", static_cast<int>(activeCloud->size()), saveName.c_str ());
	else
		PCL_ERROR("Error saving to %s\n", saveName.c_str ());
}

void PCLViewer::rgAtNeigh()
{
    ui->checkBox_rgAtSeed->setChecked(not(ui->checkBox_rgAtNeigh->isChecked()));
}

void PCLViewer::rgAtSeed()
{
    ui->checkBox_rgAtNeigh->setChecked(not(ui->checkBox_rgAtSeed->isChecked()));
}

void PCLViewer::rgRdNeigh()
{
    ui->checkBox_rgRdSeed->setChecked(not(ui->checkBox_rgRdNeigh->isChecked()));
}

void PCLViewer::rgRdSeed()
{
    ui->checkBox_rgRdNeigh->setChecked(not(ui->checkBox_rgRdSeed->isChecked()));
}

void
PCLViewer::showPREregMap()
{
	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
    makeColored(prepCloud);
    filterCloud();


	  unmarkButtons();
	  ui->pushButton_PREregMap->setStyleSheet("background-color: lightblue");
}

void
PCLViewer::showPREnorMap()
{
	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
	activeCloud = prepNorMap.makeShared();
    filterCloud();

	  unmarkButtons();
	  ui->pushButton_PREnorMap->setStyleSheet("background-color: lightblue");
}

void
PCLViewer::showSegRegMap()
{
	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
	activeCloud = rgRegMap.makeShared();
	filterCloud();

	  unmarkButtons();
	  ui->pushButton_rgRegMap->setStyleSheet("background-color: lightblue");
}

void
PCLViewer::showSegNorMap()
{
	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
	activeCloud = rgNorMap.makeShared();
	filterCloud();

	  unmarkButtons();
	  ui->pushButton_rgNorMap->setStyleSheet("background-color: lightblue");
}


void
PCLViewer::regionGrowingButtonPressed()
{
//    std::cout<<"Starting Region Growing"<<std::endl;
    double rg_start = pcl::getTime();
    RegionGrowing reGrow;

    reGrow.setClusterSize(ui->spinBox_rgClustSize->value());
    reGrow.setNoNeigh(ui->spinBox_rgNoNeigh->value());
    reGrow.setSmoothFlag(ui->checkBox_rgAtSeed->isChecked());
    reGrow.setSmoothTresh(ui->doubleSpinBox_rgAtAngle->value());
    reGrow.setResFlag(ui->checkBox_rgRdSeed->isChecked());
    reGrow.setResTresh(ui->doubleSpinBox_rgRdDist->value());
    reGrow.setCurvFlag(ui->checkBox_rgCurv->isChecked());
    reGrow.setCurvThresh(ui->doubleSpinBox_rgCurvThresh->value());
    reGrow.setUpdateFlag(ui->checkBox_rgUpd->isChecked());
    reGrow.setPointUpdateFlag(ui->checkBox_rgPw->isChecked());
    reGrow.setUpdateInterval (ui->spinBox_rgUpdInterval->value());



    regSeg.clear();
    reGrow.setInputCloud(prepCloud);
    reGrow.setNormalCloud(prepNomalCloud);
    reGrow.run(regSeg);

    double rg_end = pcl::getTime();
    rgTime = rg_end-rg_start;
    rgRegMap = regSeg.getColoredCloud();
    rgNorMap = regSeg.getNormalMap();
}


void
PCLViewer::voxelSacButtonPressed()
{
//    std::cout<<"Starting Voxel SAC"<<std::endl;

    double vs_start = pcl::getTime();

    PointCloudT::Ptr tempCloud (new PointCloudT);
    NormalCloud::Ptr tempNormal (new NormalCloud);
    *tempCloud = *prepCloud;
    *tempNormal = *prepNomalCloud;

    regSeg.clear();

	voxSAC voxSAC;

	float horAngleLRF;
	horAngleLRF = 360;
	Eigen::Vector2f verAngleLRF;
	verAngleLRF[0] = 48;
	verAngleLRF[1] = 150;

	voxSAC.setCloudSize(measuredPoints);
	voxSAC.setHorizontalMeasurementAngle(horAngleLRF);
	voxSAC.setVerticalMeasurementAngle(verAngleLRF);

	voxSAC.setIterations(ui->spinBox_vsIter->value());
	voxSAC.setMinVoxSize(ui->doubleSpinBox_vsMinVoxSize->value());
	voxSAC.setDecreaseGrowFactor(ui->spinBox_vsV2Dec->value());
	voxSAC.setMinGrowSize(ui->doubleSpinBox_vsMinGrowSize->value());

	voxSAC.setPlaneInitMaxDist(ui->doubleSpinBox_vsInitPMaxD->value());
	voxSAC.setPlaneInitMaxAng(ui->doubleSpinBox_vsInitAngMax->value());
	voxSAC.setPlaneInitDensity(ui->doubleSpinBox_vsInitPDens->value());
	voxSAC.setAngularInitCompFlag(ui->checkBox_vsInitCompAngle->isChecked());
	voxSAC.setSampleDensity(downsampleRaster);

	voxSAC.setPlaneSacAngle(ui->doubleSpinBox_vsSacPlaneMaxAngle->value());
	voxSAC.setPlaneSacDist(ui->doubleSpinBox_vsSacPlaneMaxDist->value());
	voxSAC.setPlaneSacGrowFactor(ui->doubleSpinBox_vsSacPlaneGrowFactor->value());
	voxSAC.setPlaneSacCompFlag(ui->checkBox_vsSacPlaneCompAngle->isChecked());

	voxSAC.setPlaneSacUpdate(ui->checkBox_vsPlaneUpdate->isChecked());
	voxSAC.setPlaneSacPointUpdate(ui->checkBox_vsPlanePw->isChecked());
	voxSAC.setPlaneSacUpdateInterval(ui->spinBox_vsPlaneUpdateInterval->value());

	voxSAC.setMinPlaneSize(ui->spinBox_vsMinPlaneSize->value());

	voxSAC.setInputCloud(tempCloud);
	voxSAC.setNormalCloud(tempNormal);

	voxSAC.run(regSeg);

	regSeg.analyse();

    tempCloud.reset();
    tempNormal.reset();
    double vs_end = pcl::getTime();
    vsTime = vs_end-vs_start;

    rgRegMap = regSeg.getColoredCloud();
    rgNorMap = regSeg.getNormalMap();
}

void
PCLViewer::splitMergeButtonPressed()
{
    PointCloudT::Ptr tempCloud (new PointCloudT);
    NormalCloud::Ptr tempNormal (new NormalCloud);
    *tempCloud = *prepCloud;
    *tempNormal = *prepNomalCloud;

//    std::cout<<"Starting Octree Split and Merge Segmentation"<<std::endl;
    double sam_start = pcl::getTime();
    double minResolution =ui->doubleSpinBox_smMinVoxSize->value();
    splitMerge sam;
    sam.setMinResolution(minResolution);
    sam.setInputCloud(tempCloud);
    sam.setNormalCloud(tempNormal);
    sam.setIterationCount(ui->spinBox_smIter->value());
    sam.setInitDist(ui->doubleSpinBox_smInitMaxDist->value());
    sam.setMergeMaxAngle(ui->doubleSpinBox_smMergeMaxAngle->value());
    sam.setMergeMaxDist(ui->doubleSpinBox_smMergeMaxDist->value());
    sam.setUpdateFlag(ui->checkBox_smUpdate->isChecked());
    sam.setUpdateInterval(ui->spinBox_smUpdateInterval->value());
    sam.setMinInlier(ui->spinBox_smMinInliers->value());
    sam.setMergeFlag(ui->checkBox_smMerge->isChecked());
    sam.splitProcess();
    double sam_half = pcl::getTime();
    std::cout<<"Split process took: "<<sam_half - sam_start<<std::endl;
//    std::cout<<"Starting Merging Process"<<std::endl;
    sam.mergeProcess(regSeg);
    double sam_end = pcl::getTime();
    sam.getNeighTime(smNeighTime);
    smTime = sam_end-sam_start;

    rgRegMap = regSeg.getColoredCloud();
    rgNorMap = regSeg.getNormalMap();
}



void
PCLViewer::filterCloud()
{
    // New "cloud" actor below: re-apply the Cloud Config styling afterwards.
    cloudViewVersion++;
    visibleCloud.reset (new PointCloudC);
    visibleFloor.reset (new PointCloudC);

	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
	ui->qvtkWidget->update ();

	// Display-only copy, voxel-downsampled for big clouds; activeCloud itself
	// stays the untouched full-resolution source for every computation.
	downsampleForDisplay (*activeCloud, cloudDispDownEnabled ? cloudDispDownVoxel : 0.0,
	                      *visibleCloud);

    if(floorVisible)
    {
        PointCloudT floorDisp;
        downsampleForDisplay (floorPC, cloudDispDownEnabled ? cloudDispDownVoxel : 0.0, floorDisp);
        visibleFloor->resize (floorDisp.size());
#pragma omp parallel for num_threads(g_num_threads)
        for(size_t pointCounter = 0; pointCounter < floorDisp.size(); pointCounter++)
        {
			const PointT &srcPoint = floorDisp.points[pointCounter];
			PointTC &tempPoint = visibleFloor->points[pointCounter];
			tempPoint.x = srcPoint.x;
			tempPoint.y = srcPoint.y;
			tempPoint.z = srcPoint.z;
			tempPoint.r = 0;
			tempPoint.g = 0;
			tempPoint.b = 0;
        }
    }

    viewer->removePointCloud ("cloud");
//    std::cout<<"There are "<<activeCloud->size()<<" points in the cloud"<<std::endl;
    viewer->addPointCloud (visibleCloud, "cloud");
    viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
                                              cloudPointSize, "cloud");
    if(cloudOpacity < 1.0)
        viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_OPACITY, cloudOpacity, "cloud");
    viewer->removePointCloud ("floor");
    viewer->addPointCloud (visibleFloor, "floor");
    viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 0.5, "floor");
    //std::cout<<prepCloud->size()<<std::endl;

    viewer->removePointCloud ("greyCloud");

    if(showBackground)
    {
    	backCloud.reset (new PointCloudT);
		downsampleForDisplay (*prepCloud, cloudDispDownEnabled ? cloudDispDownVoxel : 0.0, *backCloud);
		viewer->removePointCloud ("greyCloud");
		viewer->addPointCloud (backCloud, "greyCloud");
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 0.5, "greyCloud");
		viewer->setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_COLOR, 0,0,0, "greyCloud");
    }

	if(boxActive)
		drawBox();

    if(cloudColorMode != 0)
        applyCloudColorMode (cloudColorMode);

    if(showZActive)
        updateZHighlight ();

    ui->qvtkWidget->update ();
}



void
PCLViewer::loadFileButtonPressed ()
{
	loadingFile = true;
	std::ifstream fileFile ("filePos.txt");
	std::string loadFileString;
	getline(fileFile,loadFileString);
	fileFile.close();
	QString filename = QFileDialog::getOpenFileName (this, tr ("Open cloud"), loadFileString.c_str(), tr ("Point cloud data (*.pcd *.ply)"));
	if (filename.isEmpty ())
	return;

	loadFileString = filename.toStdString();
	loadFile(loadFileString);
	size_t ending = loadFileString.find_last_of('/');
	loadFileString.erase(ending, loadFileString.size()-ending);
	std::ofstream newfileFile ("filePos.txt");
	newfileFile << loadFileString;
}


void PCLViewer::loadFile(std::string selecFile)
{
	  currFileName = selecFile;
	  size_t repPos = currFileName.find(".pcd");

	  PCL_INFO("File chosen: %s\n", selecFile.c_str ());


	  double loadStart = pcl::getTime();

	  int return_status;

	    return_status = pcl::io::loadPCDFile (selecFile, *mainCloud);

	  double loadEnd = pcl::getTime();
	  loadTime = loadEnd-loadStart;
	  std::cout<<"Loading took: "<<loadEnd-loadStart<<std::endl;

	  if (return_status != 0)
	  {
	    PCL_ERROR("Error reading point cloud %s\n", selecFile.c_str ());
	    return;
	  }

	  prepCloud.reset (new PointCloudT);
	  prepNomalCloud.reset(new NormalCloud);

	  // Fresh file: drop any cached ground / stair / traversable results (incl. box edits).
	  groundCloud.clear();
	  stairsPartCloud.clear();
	  traversableCloud.clear();

	  // The Z gauge is anchored to the old map; leave it before showing the new one.
	  if(showZActive)
		  toggleShowZ();

	  showOrig();
	  measuredPoints = mainCloud->size();
	  std::cout<<"Cloud has "<<measuredPoints<<" Points."<<std::endl;


	  ui->pushButton_fullRun->setEnabled(true);
	  ui->pushButton_extractFloors->setEnabled(true);
	  ui->pushButton_showOrig->setEnabled(true);

	  ui->pushButton_PREregMap->setEnabled(false);
	  ui->pushButton_PREnorMap->setEnabled(false);
	  ui->pushButton_rgRegMap->setEnabled(false);
	  ui->pushButton_rgNorMap->setEnabled(false);
	  ui->pushButton_psShowBoth->setEnabled(false);
	  ui->pushButton_drawAllSol->setEnabled(false);
	  ui->pushButton_showStairsOnly->setEnabled(false);
	  ui->pushButton_saveStairsOnly->setEnabled(false);
	  ui->pushButton_showGround->setEnabled(false);
	  ui->pushButton_showTraversable->setEnabled(false);
	  ui->pushButton_saveTraversable->setEnabled(false);

	  unmarkButtons();
	  ui->pushButton_showOrig->setStyleSheet("background-color: lightblue");

	  //viewer->resetCamera ();
	  ui->qvtkWidget->update ();


	  refCreated =false;
	  loadingFile = false;
}

void
PCLViewer::showOrig()
{
	viewer->removeAllShapes();
	while(!vtkPointVec.empty())
	{
		vtkSmartPointer<vtkActor> actor = vtkSmartPointer<vtkActor>::New();
		actor = vtkPointVec.top();
		vtkPointVec.pop();
		viewer->getRenderWindow()->GetRenderers()->GetFirstRenderer()->RemoveActor(actor);
	}
	ui->qvtkWidget->update ();
    makeColored(mainCloud);
    filterCloud();
}


void
PCLViewer::preanalysis()
{
//    std::cout<<"Starting Pre Analysis"<<std::endl;
    Preanalysis pre;

    double preStart = pcl::getTime();

    pre.setDsFlag(ui->checkBox_dsActive->isChecked());
    pre.setDsMethod(false);
    pre.setDsResolution(ui->doubleSpinBox_dsResolution->value());
    downsampleRaster = ui->doubleSpinBox_dsResolution->value();
    int sm = 0;

    pre.setNeSearch(sm);
    pre.setSearchNeighbours(ui->spinBox_kSearch->value());
//    std::cout<<"Counter: "<<autoCounter2<<std::endl;
//    pre.setSearchNeighbours(autoCounter2 * 8);


    pre.setGpAngle(ui->doubleSpinBox_gfAngle->value());
    pre.setGpActive(ui->checkBox_gpActive->isChecked());

    pre.setPfAngle(ui->doubleSpinBox_pfAngle->value());
    pre.setPfActive(ui->checkBox_pfActive->isChecked());

    pre.setFsActive(ui->checkBox_floorSeperation->isChecked());
    pre.setFsAngle(ui->doubleSpinBox_fsAngle->value());
    pre.setFsRange(ui->doubleSpinBox_fsRange->value());

    pre.setNeMethod(0);

    prepNorMap.clear();

    *prepCloud = *mainCloud;

    pre.run(prepCloud, prepNomalCloud, prepNorMap, floorPC);

    regSeg.setFloorCloud(floorPC);

    double preEnd = pcl::getTime();

    pre.getNeTime(neTime);

    preTime = preEnd-preStart;
}

void
PCLViewer::makeColored(PointCloudT::Ptr tempCloud)
{
    activeCloud.reset (new PointCloudC);
    activeCloud->resize(tempCloud->size());
#pragma omp parallel for num_threads(g_num_threads)
    for(size_t tempIter=0; tempIter < tempCloud->size(); tempIter++)
    {
        PointTC colPoint;
        colPoint.x = tempCloud->at(tempIter).x;
        colPoint.y = tempCloud->at(tempIter).y;
        colPoint.z = tempCloud->at(tempIter).z;
        colPoint.r = 0;
        colPoint.g = 0;
        colPoint.b = 0;
        activeCloud->points[tempIter] = colPoint;
    }
}



void
PCLViewer::loadSettings(std::string fileName)
{

	std::ifstream readFile;
	try {
		readFile.open(fileName.c_str());
	}
	catch (std::ifstream::failure e) {
		std::cout << "Exception opening/reading file";
		return;
	}
	std::string linestream;
	std::string option;
	std::stringstream lines;

	int state =0;
	bool change = false;
	while(getline(readFile,linestream))
	{
		change = false;
		lines.str("");
		lines.clear();
		option="";
		option.clear();
		lines << linestream;
		lines >> option;
		if(option.find("DOUBLESPINBOXES")!=std::string::npos)
		{
			state =1;
			change=true;
		}
		if(option.find("SPINBOXES")!=std::string::npos && not(change))
		{
			state =2;
			change=true;
		}
		if(option.find("CHECKBOXES")!=std::string::npos)
		{
			state =3;
			change=true;
		}
		if(option.find("COMBOBOX")!=std::string::npos)
		{
			state =4;
			change=true;
		}

		if(state==1 && not(change))
		{
			QString optionName = QString::fromStdString(option);
			QList<QDoubleSpinBox *> allDSB = ui->centralwidget->findChildren<QDoubleSpinBox *>(optionName);
			double value;
			lines >> value;
			allDSB[0]->setValue(value);

		}
		if(state==2 && not(change))
		{
			QString optionName = QString::fromStdString(option);
			QList<QSpinBox *> allDSB = ui->centralwidget->findChildren<QSpinBox *>(optionName);
			int value;
			lines >> value;
			allDSB[0]->setValue(value);
		}
		if(state==3 && not(change))
		{
			QString optionName = QString::fromStdString(option);
			QList<QCheckBox *> allDSB = ui->centralwidget->findChildren<QCheckBox *>(optionName);
			bool value;
			lines >> value;
			allDSB[0]->setChecked(value);
		}
		if(state==4 && not(change))
		{
			QString optionName = QString::fromStdString(option);
			QList<QComboBox *> allDSB = ui->centralwidget->findChildren<QComboBox *>(optionName);
			int value;
			lines >> value;
			allDSB[0]->setCurrentIndex(value);
		}
	}
}

PCLViewer::~PCLViewer ()
{
	// Drop the render observer before the UI (and its VTK window) goes away.
	if(showZActive)
	{
		vtkRenderer* renderer = viewer->getRenderWindow ()->GetRenderers ()->GetFirstRenderer ();
		renderer->RemoveObserver (showZObserverTag);
		showZCallback = NULL;
		showZActive = false;
	}
	delete ui;
}
