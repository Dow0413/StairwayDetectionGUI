/*
 * StairVector.cpp
 *
 *  Created on: Oct 26, 2015
 *      Author: tom
 */

#include "stairs/StairVector.h"
#include <omp.h>
#include <stairs/thread_config.h>

StairVector::StairVector() {
	// TODO Auto-generated constructor stub

}

//StairVector::~StairVector() {
//	// TODO Auto-generated destructor stub
//}

regions StairVector::getAllRegions()
{
	regions output;
	size_t total = 0;
	for(size_t vecPos = 0; vecPos < stairVector.size(); vecPos++)
		total += stairVector.at(vecPos).size();
	output.regs.resize(total);

	std::vector<size_t> offsets(stairVector.size() + 1, 0);
	for(size_t vecPos = 0; vecPos < stairVector.size(); vecPos++)
		offsets[vecPos + 1] = offsets[vecPos] + stairVector.at(vecPos).size();

#pragma omp parallel for num_threads(g_num_threads)
	for(int vecPos = 0; vecPos < static_cast<int>(stairVector.size()); vecPos++)
	{
		size_t base = offsets[vecPos];
		for(size_t regionPos = 0; regionPos < stairVector.at(vecPos).size(); regionPos++)
		{
			output.regs[base + regionPos] = stairVector.at(vecPos).at(regionPos);
		}
	}
	return output;
}

PointCloudC StairVector::getColoredCloud(int pos)
{
	PointCloudC output;
	output += stairVector.at(pos).stairParts.getColoredCloud();
//	for(size_t vecPos = 0; vecPos < 1; vecPos++)
//	{
//		output += stairVector.at(vecPos).stairParts.getColoredCloud();
//	}
	return output;
}

PointCloudC StairVector::getColoredParts(int pos, bool includeRail)
{
	PointCloudC output;
	stairVector.at(pos).getColoredParts(output, includeRail);
	return output;
}

void StairVector::sort()
{
	std::sort(stairVector.begin(), stairVector.end());
}
