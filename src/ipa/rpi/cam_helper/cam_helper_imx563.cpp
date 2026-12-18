/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2020, Raspberry Pi Ltd
 * Copyright (C) 2026, Waveshare International Limited
 *
 * camera helper for imx563 sensor
 */

#include <assert.h>

#include "cam_helper.h"

using namespace RPiController;

class CamHelperImx563 : public CamHelper
{
public:
	CamHelperImx563();
	uint32_t gainCode(double gain) const override;
	double gain(uint32_t gainCode) const override;
	unsigned int hideFramesStartup() const override;
	unsigned int hideFramesModeSwitch() const override;
	unsigned int mistrustMetadataStartup() const override;
	unsigned int mistrustMetadataModeSwitch() const override;

private:
	static constexpr int frameIntegrationDiff = 22;
};

CamHelperImx563::CamHelperImx563()
	: CamHelper({}, frameIntegrationDiff)
{
}

uint32_t CamHelperImx563::gainCode(double gain) const
{
	return static_cast<uint32_t>(1024 - 1024 / gain);
}

double CamHelperImx563::gain(uint32_t gainCode) const
{
	return 1024.0 / (1024 - gainCode);
}

unsigned int CamHelperImx563::hideFramesStartup() const { return 2; }
unsigned int CamHelperImx563::hideFramesModeSwitch() const { return 2; }
unsigned int CamHelperImx563::mistrustMetadataStartup() const { return 2; }
unsigned int CamHelperImx563::mistrustMetadataModeSwitch() const { return 2; }

static CamHelper *create()
{
	return new CamHelperImx563();
}

static RegisterCamHelper reg("imx563", &create);
