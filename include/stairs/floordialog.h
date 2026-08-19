#ifndef FLOORDIALOG_H_
#define FLOORDIALOG_H_

#include <vector>
#include <functional>

#include <QDialog>
#include <QWidget>

class QLineEdit;
class QLabel;
class QPushButton;
class QMouseEvent;
class QPaintEvent;
class QButtonGroup;
class QCheckBox;
class QDoubleSpinBox;
class QSlider;
class QSpinBox;

/*
 * Draws a Z-value histogram (raw counts as bars, smoothed counts as a red line,
 * mirroring the interactive floor picking script) and lets the user mark floor /
 * platform peaks by clicking. Pure view + interaction code: no detection logic.
 */
class FloorHistogramWidget : public QWidget
{
	Q_OBJECT

public:
	explicit FloorHistogramWidget(QWidget *parent = 0);

	void setData(const std::vector<double> &binCenters,
	             const std::vector<double> &rawCounts,
	             const std::vector<double> &smoothCounts);

	void clearSelection();
	const std::vector<double> &selectedZ() const { return selected; }

protected:
	void paintEvent(QPaintEvent *event);
	void mousePressEvent(QMouseEvent *event);
	void mouseMoveEvent(QMouseEvent *event);
	void leaveEvent(QEvent *event);
	QSize minimumSizeHint() const;

private:
	double zToX(double z) const;
	double xToZ(double px) const;
	int zToBin(double z) const;
	QRect plotRect() const;

	std::vector<double> centers;
	std::vector<double> rawHist;
	std::vector<double> smoothHist;
	std::vector<double> selected;

	double binWidth;
	double hoverZ;
	bool hoverValid;
};

// Turns the clicked Z positions into refined floor heights (RANSAC plane fit
// on the Z slice, same parameters as the reference script). Supplied by the caller.
typedef std::function<std::vector<double> (const std::vector<double> &)> FloorRefineFunc;

/*
 * Dialog around the histogram: click peaks, press OK to refine the clicked Z
 * values and show them (comma separated, copyable) in the line edit, Close to
 * return to the main window.
 */
class FloorSelectDialog : public QDialog
{
	Q_OBJECT

public:
	explicit FloorSelectDialog(const std::vector<double> &binCenters,
	                           const std::vector<double> &rawCounts,
	                           const std::vector<double> &smoothCounts,
	                           FloorRefineFunc refineFunc,
	                           QWidget *parent = 0);

private slots:
	void confirmClicked();

private:
	FloorHistogramWidget *histWidget;
	QLineEdit *resultLine;
	FloorRefineFunc refine;
};

/*
 * Non-modal dialog for the displayed point cloud's look: color mode
 * (0 = original, 1 = black, 2 = white, 3 = by height Z), opacity, point size
 * and a display-only voxel downsampling (the detection pipeline and saving
 * always keep the original points). Changes preview live; OK keeps them,
 * Close (or Esc / the window X) discards them.
 */
class CloudConfigDialog : public QDialog
{
	Q_OBJECT

public:
	explicit CloudConfigDialog(QWidget *parent = 0);

	// Puts the widgets into the given state without emitting change signals.
	void setSettings(int mode, double opacity, bool downEnabled, double voxel, int pointSize);

signals:
	void colorModeChanged(int mode);
	void opacityChanged(double value);
	void downsampleChanged(bool enabled, double voxel);
	void pointSizeChanged(int size);
	// OK was pressed: keep the currently previewed configuration.
	void settingsApplied();

private:
	QButtonGroup *colorButtons;
	QSlider *opacitySlider;
	QDoubleSpinBox *opacitySpin;
	QCheckBox *downCheck;
	QDoubleSpinBox *voxelSpin;
	QSpinBox *pointSizeSpin;
};

#endif /* FLOORDIALOG_H_ */
