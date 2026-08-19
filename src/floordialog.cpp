/*
 * floordialog.cpp
 *
 * Z histogram dialog for interactive floor height extraction. The histogram
 * (0.1 m bins, 3-bin smoothing) and the click-to-mark interaction mirror the
 * reference Python script; the actual refinement runs in the caller-supplied
 * callback.
 */

#include <stairs/floordialog.h>

#include <cmath>
#include <cstdio>
#include <algorithm>

#include <QApplication>
#include <QBrush>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QStringList>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QRadioButton>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QSpinBox>
#include <QGridLayout>
#include <QButtonGroup>

// ---------------------------------------------------------------- histogram

FloorHistogramWidget::FloorHistogramWidget(QWidget *parent) :
	QWidget(parent),
	binWidth(0.1),
	hoverZ(0.0),
	hoverValid(false)
{
	setMouseTracking(true);
	setMinimumSize(560, 340);
	setBackgroundRole(QPalette::Base);
	setAutoFillBackground(true);
}

void FloorHistogramWidget::setData(const std::vector<double> &binCenters,
                                   const std::vector<double> &rawCounts,
                                   const std::vector<double> &smoothCounts)
{
	centers = binCenters;
	rawHist = rawCounts;
	smoothHist = smoothCounts;
	selected.clear();
	hoverValid = false;
	if(centers.size() > 1)
		binWidth = centers[1] - centers[0];
	else
		binWidth = 0.1;
	update();
}

void FloorHistogramWidget::clearSelection()
{
	selected.clear();
	update();
}

QRect FloorHistogramWidget::plotRect() const
{
	return QRect(58, 18, width() - 58 - 14, height() - 18 - 40);
}

double FloorHistogramWidget::zToX(double z) const
{
	if(centers.empty())
		return 0.0;
	double zMin = centers.front() - binWidth * 0.5;
	double zMax = centers.back() + binWidth * 0.5;
	QRect r = plotRect();
	return r.left() + (z - zMin) / (zMax - zMin) * r.width();
}

double FloorHistogramWidget::xToZ(double px) const
{
	if(centers.empty())
		return 0.0;
	double zMin = centers.front() - binWidth * 0.5;
	double zMax = centers.back() + binWidth * 0.5;
	QRect r = plotRect();
	return zMin + (px - r.left()) / r.width() * (zMax - zMin);
}

int FloorHistogramWidget::zToBin(double z) const
{
	if(centers.empty())
		return -1;
	int bin = static_cast<int>(std::floor((z - centers.front()) / binWidth + 0.5));
	if(bin < 0)
		bin = 0;
	if(bin >= static_cast<int>(centers.size()))
		bin = static_cast<int>(centers.size()) - 1;
	return bin;
}

QSize FloorHistogramWidget::minimumSizeHint() const
{
	return QSize(560, 340);
}

void FloorHistogramWidget::paintEvent(QPaintEvent *)
{
	QPainter painter(this);
	painter.setRenderHint(QPainter::Antialiasing, true);

	QRect r = plotRect();

	// Frame + background
	painter.setPen(QPen(palette().mid().color(), 1));
	painter.setBrush(QBrush(Qt::white));
	painter.drawRect(r);

	if(centers.empty())
	{
		painter.setPen(QPen(palette().text().color()));
		painter.drawText(r, Qt::AlignCenter, tr("No data"));
		return;
	}

	double zMin = centers.front() - binWidth * 0.5;
	double zMax = centers.back() + binWidth * 0.5;
	double countMax = 1.0;
	for(size_t i = 0; i < rawHist.size(); i++)
		countMax = std::max(countMax, rawHist[i]);
	for(size_t i = 0; i < smoothHist.size(); i++)
		countMax = std::max(countMax, smoothHist[i]);
	countMax *= 1.05;

	// Nice round step for the axis ticks
	double step = binWidth;
	while((zMax - zMin) / step > 12.0)
		step *= 2.0;

	// Grid + tick labels
	painter.setPen(QPen(QColor(200, 200, 200), 1, Qt::DotLine));
	QFontMetrics fm(painter.font());
	for(double z = std::ceil(zMin / step) * step; z <= zMax + 1e-9; z += step)
	{
		int x = static_cast<int>(zToX(z));
		if(x < r.left() || x > r.right())
			continue;
		painter.drawLine(x, r.top(), x, r.bottom());
		painter.setPen(QPen(palette().text().color()));
		QString label = QString::number(z, 'f', step < 1.0 ? 2 : 0);
		painter.drawText(x - fm.horizontalAdvance(label) / 2, r.bottom() + 18, label);
		painter.setPen(QPen(QColor(200, 200, 200), 1, Qt::DotLine));
	}
	for(int i = 1; i < 4; i++)
	{
		int y = r.bottom() - static_cast<int>(r.height() * (i / 4.0));
		painter.drawLine(r.left(), y, r.right(), y);
		painter.setPen(QPen(palette().text().color()));
		QString label = QString::number(countMax * i / 4.0, 'f', 0);
		painter.drawText(r.left() - fm.horizontalAdvance(label) - 6,
		                 y + fm.height() / 4, label);
		painter.setPen(QPen(QColor(200, 200, 200), 1, Qt::DotLine));
	}

	// Raw histogram bars (semi transparent blue)
	painter.setPen(Qt::NoPen);
	painter.setBrush(QBrush(QColor(100, 149, 237, 90)));
	for(size_t i = 0; i < centers.size(); i++)
	{
		if(rawHist[i] <= 0.0)
			continue;
		int x0 = static_cast<int>(zToX(centers[i] - binWidth * 0.5));
		int x1 = static_cast<int>(zToX(centers[i] + binWidth * 0.5));
		int h = static_cast<int>(r.height() * rawHist[i] / countMax);
		painter.drawRect(x0, r.bottom() - h, std::max(1, x1 - x0), h);
	}

	// Smoothed curve (red)
	if(!smoothHist.empty())
	{
		QPolygonF poly;
		for(size_t i = 0; i < centers.size(); i++)
			poly << QPointF(zToX(centers[i]), r.bottom() - r.height() * smoothHist[i] / countMax);
		painter.setPen(QPen(QColor(200, 30, 30), 2));
		painter.setBrush(Qt::NoBrush);
		painter.drawPolyline(poly);
	}

	// Selected peaks: dashed marker line + value label on top
	for(size_t i = 0; i < selected.size(); i++)
	{
		int x = static_cast<int>(zToX(selected[i]));
		painter.setPen(QPen(QColor(139, 0, 139), 2, Qt::DashLine));
		painter.drawLine(x, r.top(), x, r.bottom());
		painter.setBrush(QBrush(QColor(139, 0, 139)));
		QPolygonF marker;
		marker << QPointF(x, r.top()) << QPointF(x - 5, r.top() - 8) << QPointF(x + 5, r.top() - 8);
		painter.drawPolygon(marker);
		painter.setPen(QPen(QColor(139, 0, 139)));
		QString label = QString::number(selected[i], 'f', 2);
		int lx = std::min(std::max(x - fm.horizontalAdvance(label) / 2, r.left()), r.right() - fm.horizontalAdvance(label));
		painter.drawText(lx, r.top() - 11, label);
	}

	// Hover crosshair
	if(hoverValid)
	{
		int x = static_cast<int>(zToX(hoverZ));
		painter.setPen(QPen(QColor(120, 120, 120), 1, Qt::DotLine));
		painter.drawLine(x, r.top(), x, r.bottom());
		QString label = QString("z = %1").arg(hoverZ, 0, 'f', 2);
		painter.setPen(QPen(palette().text().color()));
		painter.drawText(r.left() + 6, r.top() + fm.height(), label);
	}

	// Axis titles
	painter.setPen(QPen(palette().text().color()));
	painter.drawText(r.left() + r.width() / 2 - 15, height() - 4, tr("Z (m)"));
	painter.save();
	painter.translate(14, r.top() + r.height() / 2 + 30);
	painter.rotate(-90);
	painter.drawText(0, 0, tr("Point count"));
	painter.restore();
}

void FloorHistogramWidget::mousePressEvent(QMouseEvent *event)
{
	if(centers.empty() || !plotRect().contains(event->pos()))
	{
		update();
		return;
	}

	if(event->button() == Qt::LeftButton)
	{
		// Snap to the nearest bin centre and keep the list sorted + duplicate free
		int bin = zToBin(xToZ(event->pos().x()));
		double z = centers[bin];
		bool known = false;
		for(size_t i = 0; i < selected.size(); i++)
			if(std::fabs(selected[i] - z) < binWidth * 0.5)
				known = true;
		if(!known)
			selected.insert(std::lower_bound(selected.begin(), selected.end(), z), z);
	}
	else if(event->button() == Qt::RightButton)
	{
		// Remove the mark closest to the click
		double bestDist = 20.0;
		int bestIdx = -1;
		for(size_t i = 0; i < selected.size(); i++)
		{
			double dist = std::fabs(zToX(selected[i]) - event->pos().x());
			if(dist < bestDist)
			{
				bestDist = dist;
				bestIdx = static_cast<int>(i);
			}
		}
		if(bestIdx >= 0)
			selected.erase(selected.begin() + bestIdx);
	}
	update();
}

void FloorHistogramWidget::mouseMoveEvent(QMouseEvent *event)
{
	QRect r = plotRect();
	hoverValid = r.contains(event->pos());
	if(hoverValid)
		hoverZ = xToZ(event->pos().x());
	update();
}

void FloorHistogramWidget::leaveEvent(QEvent *)
{
	hoverValid = false;
	update();
}

// ------------------------------------------------------------------- dialog

FloorSelectDialog::FloorSelectDialog(const std::vector<double> &binCenters,
                                     const std::vector<double> &rawCounts,
                                     const std::vector<double> &smoothCounts,
                                     FloorRefineFunc refineFunc,
                                     QWidget *parent) :
	QDialog(parent),
	histWidget(new FloorHistogramWidget(this)),
	resultLine(new QLineEdit(this)),
	refine(refineFunc)
{
	setWindowTitle(tr("Extract Floors - click the peaks"));
	setModal(true);
	resize(1000, 560);

	histWidget->setData(binCenters, rawCounts, smoothCounts);

	QLabel *hint = new QLabel(
		tr("Left click: mark a floor / platform peak (right click removes a mark).\n"
		   "OK: refines the marked Z values with a plane fit and shows them in the field below (copyable)."),
		this);
	hint->setWordWrap(true);

	resultLine->setReadOnly(true);
	resultLine->setPlaceholderText(tr("Floor Z values appear here after pressing OK"));

	QPushButton *okButton = new QPushButton(tr("OK"), this);
	QPushButton *closeButton = new QPushButton(tr("Close"), this);
	connect(okButton, SIGNAL(clicked()), this, SLOT(confirmClicked()));
	connect(closeButton, SIGNAL(clicked()), this, SLOT(close()));

	QVBoxLayout *mainLayout = new QVBoxLayout(this);
	mainLayout->addWidget(histWidget, 1);
	mainLayout->addWidget(hint);

	QHBoxLayout *bottomLayout = new QHBoxLayout();
	bottomLayout->addWidget(okButton);
	bottomLayout->addWidget(closeButton);
	bottomLayout->addWidget(resultLine, 1);
	mainLayout->addLayout(bottomLayout);

	setLayout(mainLayout);
}

void FloorSelectDialog::confirmClicked()
{
	QStringList parts;
	std::vector<double> clicked = histWidget->selectedZ();

	if(refine && !clicked.empty())
	{
		QApplication::setOverrideCursor(Qt::WaitCursor);
		std::vector<double> refined = refine(clicked);
		QApplication::restoreOverrideCursor();

		for(size_t i = 0; i < refined.size(); i++)
			parts << QString::number(refined[i], 'f', 4);
	}

	if(parts.isEmpty())
		resultLine->setText(tr("No valid floor found"));
	else
		resultLine->setText(parts.join(", "));
}

// ---------------------------------------------------------- cloud config

CloudConfigDialog::CloudConfigDialog(QWidget *parent) :
	QDialog(parent)
{
	setWindowTitle(tr("Point Cloud Display"));
	setModal(false);
	setMinimumWidth(280);

	QGroupBox *colorGroup = new QGroupBox(tr("Color"), this);
	QRadioButton *origRadio = new QRadioButton(tr("Original"), colorGroup);
	QRadioButton *blackRadio = new QRadioButton(tr("Black"), colorGroup);
	QRadioButton *whiteRadio = new QRadioButton(tr("White"), colorGroup);
	QRadioButton *heightRadio = new QRadioButton(tr("Height (Z)"), colorGroup);
	origRadio->setChecked(true);

	colorButtons = new QButtonGroup(this);
	colorButtons->setExclusive(true);
	colorButtons->addButton(origRadio, 0);
	colorButtons->addButton(blackRadio, 1);
	colorButtons->addButton(whiteRadio, 2);
	colorButtons->addButton(heightRadio, 3);

	QVBoxLayout *colorLayout = new QVBoxLayout(colorGroup);
	colorLayout->addWidget(origRadio);
	colorLayout->addWidget(blackRadio);
	colorLayout->addWidget(whiteRadio);
	colorLayout->addWidget(heightRadio);

	QGroupBox *opacityGroup = new QGroupBox(tr("Opacity"), this);
	opacitySlider = new QSlider(Qt::Horizontal, opacityGroup);
	opacitySlider->setRange(5, 100);
	opacitySlider->setValue(100);
	opacitySpin = new QDoubleSpinBox(opacityGroup);
	opacitySpin->setRange(0.05, 1.0);
	opacitySpin->setSingleStep(0.05);
	opacitySpin->setDecimals(2);
	opacitySpin->setValue(1.0);

	QHBoxLayout *opacityLayout = new QHBoxLayout(opacityGroup);
	opacityLayout->addWidget(opacitySlider, 1);
	opacityLayout->addWidget(opacitySpin);

	QGroupBox *displayGroup = new QGroupBox(tr("Display (view only)"), this);
	downCheck = new QCheckBox(tr("Downsample for display"), displayGroup);
	downCheck->setChecked(true);
	QLabel *voxelLabel = new QLabel(tr("Voxel size (m)"), displayGroup);
	voxelSpin = new QDoubleSpinBox(displayGroup);
	voxelSpin->setRange(0.005, 0.1);
	voxelSpin->setSingleStep(0.005);
	voxelSpin->setDecimals(3);
	voxelSpin->setValue(0.02);
	QLabel *pointSizeLabel = new QLabel(tr("Point size"), displayGroup);
	pointSizeSpin = new QSpinBox(displayGroup);
	pointSizeSpin->setRange(1, 10);
	pointSizeSpin->setValue(5);

	QLabel *displayHint = new QLabel(
		tr("Downsampling only affects what is drawn (large clouds render much smoother) "
		   "and kicks in when the cloud has many points; detection, results and saving "
		   "always use the original points."), displayGroup);
	displayHint->setWordWrap(true);

	QGridLayout *displayLayout = new QGridLayout(displayGroup);
	displayLayout->addWidget(downCheck, 0, 0, 1, 2);
	displayLayout->addWidget(voxelLabel, 1, 0);
	displayLayout->addWidget(voxelSpin, 1, 1);
	displayLayout->addWidget(pointSizeLabel, 2, 0);
	displayLayout->addWidget(pointSizeSpin, 2, 1);
	displayLayout->addWidget(displayHint, 3, 0, 1, 2);

	QLabel *hint = new QLabel(
		tr("Changes preview immediately. OK keeps them; Close (or Esc) discards them "
		   "and restores the last confirmed configuration. Switching views keeps the "
		   "confirmed settings."), this);
	hint->setWordWrap(true);

	// OK keeps the previewed configuration, Close discards the changes made in
	// this dialog (reject() also covers the window X and Esc).
	QPushButton *okButton = new QPushButton(tr("OK"), this);
	QPushButton *closeButton = new QPushButton(tr("Close"), this);
	connect(okButton, &QPushButton::clicked, this, [this]()
	{
		emit settingsApplied();
		accept();
	});
	connect(closeButton, SIGNAL(clicked()), this, SLOT(reject()));

	QHBoxLayout *buttonRow = new QHBoxLayout();
	buttonRow->addStretch(1);
	buttonRow->addWidget(okButton);
	buttonRow->addWidget(closeButton);

	QVBoxLayout *mainLayout = new QVBoxLayout(this);
	mainLayout->addWidget(colorGroup);
	mainLayout->addWidget(opacityGroup);
	mainLayout->addWidget(displayGroup);
	mainLayout->addWidget(hint);
	mainLayout->addLayout(buttonRow);
	setLayout(mainLayout);

	// Emit colorModeChanged: 0 = original, 1 = black, 2 = white, 3 = height Z
	connect(origRadio, &QRadioButton::toggled, this, [this](bool on)
	{
		if(on)
			emit colorModeChanged(0);
	});
	connect(blackRadio, &QRadioButton::toggled, this, [this](bool on)
	{
		if(on)
			emit colorModeChanged(1);
	});
	connect(whiteRadio, &QRadioButton::toggled, this, [this](bool on)
	{
		if(on)
			emit colorModeChanged(2);
	});
	connect(heightRadio, &QRadioButton::toggled, this, [this](bool on)
	{
		if(on)
			emit colorModeChanged(3);
	});

	// Keep slider and spin box in sync; whichever changes first lets the other
	// one's handler emit the single opacityChanged for the pair.
	connect(opacitySlider, &QSlider::valueChanged, this, [this](int value)
	{
		const double opacity = value / 100.0;
		if(std::fabs(opacitySpin->value() - opacity) > 1e-3)
			opacitySpin->setValue(opacity);
		else
			emit opacityChanged(opacity);
	});
	connect(opacitySpin, static_cast<void (QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
	        this, [this](double opacity)
	{
		const int sliderValue = static_cast<int>(std::lround(opacity * 100.0));
		if(opacitySlider->value() != sliderValue)
			opacitySlider->setValue(sliderValue);
		else
			emit opacityChanged(opacity);
	});

	// Display-only downsampling: apply the checkbox immediately, the voxel size
	// when editing finishes (a rebuild per spinner tick would stutter).
	connect(downCheck, &QCheckBox::toggled, this, [this](bool on)
	{
		voxelSpin->setEnabled(on);
		emit downsampleChanged(on, voxelSpin->value());
	});
	connect(voxelSpin, &QDoubleSpinBox::editingFinished, this, [this]()
	{
		emit downsampleChanged(downCheck->isChecked(), voxelSpin->value());
	});
	connect(pointSizeSpin, static_cast<void (QSpinBox::*)(int)>(&QSpinBox::valueChanged),
	        this, [this](int size)
	{
		emit pointSizeChanged(size);
	});
}

void CloudConfigDialog::setSettings(int mode, double opacity, bool downEnabled, double voxel, int pointSize)
{
	// Pure widget sync (used when reverting); signals stay blocked so this does
	// not fire another round of live-apply notifications.
	QRadioButton *modeRadio = (mode >= 0 && mode < 4)
	                          ? qobject_cast<QRadioButton*>(colorButtons->button(mode)) : NULL;
	if(modeRadio)
	{
		modeRadio->blockSignals(true);
		colorButtons->setExclusive(false);
		for(QAbstractButton *btn : colorButtons->buttons())
			btn->setChecked(btn == modeRadio);
		colorButtons->setExclusive(true);
		modeRadio->blockSignals(false);
	}

	opacitySlider->blockSignals(true);
	opacitySpin->blockSignals(true);
	const int sliderValue = static_cast<int>(std::lround(std::min(1.0, std::max(0.05, opacity)) * 100.0));
	opacitySlider->setValue(sliderValue);
	opacitySpin->setValue(sliderValue / 100.0);
	opacitySlider->blockSignals(false);
	opacitySpin->blockSignals(false);

	downCheck->blockSignals(true);
	downCheck->setChecked(downEnabled);
	downCheck->blockSignals(false);

	voxelSpin->blockSignals(true);
	voxelSpin->setValue(voxel);
	voxelSpin->setEnabled(downEnabled);
	voxelSpin->blockSignals(false);

	pointSizeSpin->blockSignals(true);
	pointSizeSpin->setValue(pointSize);
	pointSizeSpin->blockSignals(false);
}
