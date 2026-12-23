// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_INCIDENT_DIFFUSE_LAYOUT_GLSL
#define OVR_INCIDENT_DIFFUSE_LAYOUT_GLSL
#include "incident_moments.glsl"
struct IncidentReceiver { vec4 position,normal; };
struct IncidentResolved { vec4 second,fourth,lower,upper,raw; };
layout(set=0,binding=0,std430) readonly buffer IncidentReceivers { IncidentReceiver incidentReceivers[]; };
layout(set=0,binding=2,std430) buffer IncidentRecords { IncidentMoments incidentRecords[]; };
#ifndef OVR_INCIDENT_PREPARATION
layout(set=0,binding=3,std430) writeonly buffer IncidentResults { IncidentResolved incidentResults[]; };
#endif
layout(push_constant) uniform IncidentParameters { uvec4 counts,control; } incident;
#endif
