/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * cam_helper_sc230ai.cpp - camera helper for the SmartSens SC230AI
 * (Grabette IO port, matches firmware/cameras/sc230ai/sc230ai.c).
 *
 * The driver exposes V4L2_CID_ANALOGUE_GAIN as total gain x1000
 * (1000..49600) and no embedded data.
 */
#include "cam_helper.h"

namespace {

using namespace RPiController;

class CamHelperSc230ai : public CamHelper
{
public:
	CamHelperSc230ai();
	uint32_t gainCode(double gain) const override;
	double gain(uint32_t gainCode) const override;
	unsigned int hideFramesStartup() const override;
	unsigned int hideFramesModeSwitch() const override;
	unsigned int mistrustMetadataStartup() const override;
	unsigned int mistrustMetadataModeSwitch() const override;

private:
	/* Frame length minus max integration time, in lines (driver offset). */
	static constexpr int frameIntegrationDiff = 5;
};

CamHelperSc230ai::CamHelperSc230ai()
	: CamHelper({}, frameIntegrationDiff)
{
}

uint32_t CamHelperSc230ai::gainCode(double gain) const
{
	return static_cast<uint32_t>(gain * 1000.0);
}

double CamHelperSc230ai::gain(uint32_t gainCode) const
{
	return static_cast<double>(gainCode) / 1000.0;
}

unsigned int CamHelperSc230ai::hideFramesStartup() const { return 2; }
unsigned int CamHelperSc230ai::hideFramesModeSwitch() const { return 2; }
unsigned int CamHelperSc230ai::mistrustMetadataStartup() const { return 2; }
unsigned int CamHelperSc230ai::mistrustMetadataModeSwitch() const { return 2; }

CamHelper *create()
{
	return new CamHelperSc230ai();
}

RegisterCamHelper reg("sc230ai", &create);

} /* namespace */
