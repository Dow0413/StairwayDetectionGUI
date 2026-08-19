#include <stairs/planeshape.h>
#include <omp.h>
#include <stairs/thread_config.h>

planeshape::planeshape()
{
	// Angle difference allowed to horizontal (treads) or vertical (risers) plane
	angleMargin = 30.0;
	// Width requirement
	widthReq << 0.0,10.0;
	treadDepth << 0,0.50;
	riserHeight << 0,0.24;
}

void planeshape::filterSc(regions& stairTreads, regions& stairRisers)
{
	stairTreads.clear();
	stairRisers.clear();

	int nthreads = g_num_threads;
	std::vector<std::vector<segmentPatch> > threadTreads(nthreads);
	std::vector<std::vector<segmentPatch> > threadRisers(nthreads);

#pragma omp parallel num_threads(nthreads)
	{
		int tid = omp_get_thread_num();
#pragma omp for schedule(static)
		for(int regCounter=0; regCounter < static_cast<int>(segments.size()); regCounter++)
		{
			float z_dir_main_ev = 90 - acos(fabs(segments.at(regCounter).eigen_vectors(2,2)))/M_PI*180;
			float z_dir = acos(fabs(segments.at(regCounter).eigen_vectors(2,0)))/M_PI*180;
			if(z_dir < angleMargin && fabs(z_dir_main_ev) < angleMargin)
			{
				Eigen::Vector3f dimensions = segments.at(regCounter).middleExtensions;
				if(dimensions[0] > widthReq[0] && dimensions[0] < widthReq[1])
				{
					if(dimensions[1] > treadDepth[0] && dimensions[1] < treadDepth[1])
					{
						threadTreads[tid].push_back(segments.at(regCounter));
					}
				}
			}
			if(fabs(z_dir-90) < angleMargin && fabs(z_dir_main_ev) < angleMargin)
			{
				Eigen::Vector3f dimensions = segments.at(regCounter).middleExtensions;
				if(dimensions[0] > widthReq[0] && dimensions[0] < widthReq[1])
				{
					if(dimensions[1] > riserHeight[0] && dimensions[1] < riserHeight[1])
					{
						segments.at(regCounter).getMaxHeight();
						threadRisers[tid].push_back(segments.at(regCounter));
					}
				}

			}
		}
	}

	for (int t = 0; t < nthreads; t++)
	{
		stairTreads.regs.insert(stairTreads.regs.end(), threadTreads[t].begin(), threadTreads[t].end());
		stairRisers.regs.insert(stairRisers.regs.end(), threadRisers[t].begin(), threadRisers[t].end());
	}
}
