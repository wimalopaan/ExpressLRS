#pragma once

#include "CRSFParameters.h"
#include "WmFeatures.h"
#include <stdio.h>

struct WmFeatureInfo
{
    char versionValue[11]{};
    char featureValue[11]{};
    stringParameter version{{"WM Version", CRSF_INFO}, versionValue};
    stringParameter features{{"WM Features", CRSF_INFO}, featureValue};

    explicit WmFeatureInfo(uint32_t mask)
    {
        snprintf(versionValue, sizeof(versionValue), "%lu", static_cast<unsigned long>(WmFeatures::Version));
        snprintf(featureValue, sizeof(featureValue), "0x%08lX", static_cast<unsigned long>(mask));
    }
};
