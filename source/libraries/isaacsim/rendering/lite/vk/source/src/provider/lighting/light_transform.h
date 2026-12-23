// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdlib>
#include "direct_lights.h"
#include "environment.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ovr::lighting {

// Shared by public scene ingestion and resident transform publication. Matrices
// use USD's row-vector convention; positions and half-edges are world-space.
inline Light transformLight(const LightDefinition& definition, const double* matrix) {
  Light light = definition.light;
  if (!definition.enabled) return light;
  for (int i = 0; i < 16; ++i)
    if (!std::isfinite(matrix[i]))
      throw std::runtime_error("Non-finite light transform: " + definition.path);
  // UsdLux shaping, and the IES azimuth axis: the light's local +X.
  light.focus = definition.focus;
  light.focusTint = definition.focusTint;
  light.areaOuterConeCos = definition.areaOuterConeCos;
  light.areaInnerConeCos = definition.areaInnerConeCos;
  {
    const double length = std::sqrt(matrix[0] * matrix[0] + matrix[1] * matrix[1] + matrix[2] * matrix[2]);
    if (length > 1e-20)
      for (int c = 0; c < 3; ++c) light.photometricAxis[c] = float(matrix[c] / length);
  }
  if (definition.cylinderFacet >= 0) {
    constexpr double pi = 3.141592653589793;
    constexpr int sides = LightDefinition::cylinderFacets;
    if (definition.cylinderFacet >= sides || !(definition.radius > 0) ||
        !(definition.width > 0) || !std::isfinite(definition.radius) ||
        !std::isfinite(definition.width))
      throw std::runtime_error("Invalid cylinder emitter: " + definition.path);
    const double halfAngle = pi / sides;
    const double height = 2 * definition.radius * std::sin(halfAngle);
    const double apothem = definition.radius * std::cos(halfAngle);
    double totalArea = 0;
    double facet[16]{};
    for (int side = 0; side < sides; ++side) {
      const double angle = 2 * pi * side / sides;
      const double y = std::cos(angle), z = std::sin(angle);
      double tangent[3];
      for (int c = 0; c < 3; ++c) tangent[c] = -z * matrix[4+c] + y * matrix[8+c];
      const double cross[3]{matrix[1]*tangent[2]-matrix[2]*tangent[1],
                            matrix[2]*tangent[0]-matrix[0]*tangent[2],
                            matrix[0]*tangent[1]-matrix[1]*tangent[0]};
      totalArea += definition.width * height *
          std::sqrt(cross[0]*cross[0]+cross[1]*cross[1]+cross[2]*cross[2]);
      if (side != definition.cylinderFacet) continue;
      for (int c = 0; c < 4; ++c) {
        facet[c] = matrix[c];
        facet[4+c] = -z * matrix[4+c] + y * matrix[8+c];
        facet[8+c] = -y * matrix[4+c] - z * matrix[8+c];
        facet[12+c] = matrix[12+c] + apothem * (y * matrix[4+c] + z * matrix[8+c]);
      }
    }
    if (!(totalArea > 1e-10) || !std::isfinite(totalArea))
      throw std::runtime_error("Degenerate cylinder emitter: " + definition.path);
    LightDefinition panel = definition;
    panel.cylinderFacet = -1;
    panel.height = float(height);
    panel.normalize = false;
    panel.light.areaConePerPoint = false;
    // Match total cylindrical emission for uniform radial scaling. For a
    // general affine transform the prism approximates the elliptical perimeter.
    panel.scale *= definition.normalize ? float(1 / totalArea) :
        float(halfAngle / std::sin(halfAngle));
    auto result = transformLight(panel, facet);
    // The profile stays about the cylinder's emission axis (its -Z), as on the light the facets
    // approximate.
    const double length =
        std::sqrt(matrix[8] * matrix[8] + matrix[9] * matrix[9] + matrix[10] * matrix[10]);
    if (length > 1e-20)
        for (int c = 0; c < 3; ++c) result.photometricPolar[c] = float(-matrix[8 + c] / length);
    return result;
  }
  for (int c = 0; c < 3; ++c) {
    light.position[c] = float(matrix[12+c]);
    light.direction[c] = float(-matrix[8+c]);
  }
  float scale = definition.scale;
  // Directional lights carry tan(angle/2) in radius: the sun's penumbra.
  if (light.type == LightType::Directional)
    light.radius = float(std::max(1e-6, std::tan(std::min(double(definition.angle), 179.0) *
                                                 3.141592653589793 / 360)));
  if (light.type == LightType::Rectangle) {
    for (int c = 0; c < 3; ++c) {
      light.axisU[c] = float(matrix[c] * definition.width * .5);
      light.axisV[c] = float(matrix[4+c] * definition.height * .5);
    }
    double cross[3]{double(light.axisU[1])*light.axisV[2]-double(light.axisU[2])*light.axisV[1],
                    double(light.axisU[2])*light.axisV[0]-double(light.axisU[0])*light.axisV[2],
                    double(light.axisU[0])*light.axisV[1]-double(light.axisU[1])*light.axisV[0]};
    double norm = 0, orientation = 0;
    for (int c = 0; c < 3; ++c) {
      norm += cross[c]*cross[c];
      orientation += cross[c]*matrix[8+c];
    }
    norm = std::sqrt(norm);
    if (!std::isfinite(norm) || norm < 1e-10 || std::abs(orientation) < 1e-20)
      throw std::runtime_error("Degenerate rectangle: " + definition.path);
    for (int c = 0; c < 3; ++c)
      light.direction[c] = float(cross[c]/norm)*(orientation > 0 ? -1.f : 1.f);
    if (definition.normalize) scale /= float(4*norm);
  } else if (light.type == LightType::Point || light.type == LightType::Spot) {
    if (definition.diskSpot) {
      // Shaped disks use a bounded spot approximation. Their normal radiant
      // intensity is radiance times projected disk area, not sphere area/4.
      const double cross[3]{matrix[1]*matrix[6]-matrix[2]*matrix[5],
                            matrix[2]*matrix[4]-matrix[0]*matrix[6],
                            matrix[0]*matrix[5]-matrix[1]*matrix[4]};
      const double areaScale=std::sqrt(cross[0]*cross[0]+cross[1]*cross[1]+cross[2]*cross[2]);
      if (!(areaScale>1e-10) || !std::isfinite(areaScale))
        throw std::runtime_error("Degenerate shaped disk: " + definition.path);
      const double radius=definition.radius*std::sqrt(areaScale);
      scale *= definition.normalize ? 1.f : float(3.141592653589793*radius*radius);
      light.radius=std::max(float(radius),1e-6f);
      // A Lambertian disk's radiant intensity also falls with cos(theta)
      // off its normal (RTX: core/lighting/disk_spot's pool fades to the
      // cone edge). The focus term computes tint + (1 - tint) |cos|^focus,
      // so an untinted focus f becomes f + 1. A tinted focus keeps its own.
      if (light.focusTint == std::array<float,3>{0,0,0}) light.focus += 1;
      for (float& c : light.intensity) c *= scale;
      return light;
    }
    double radiusScale = 0;
    for (int axis = 0; axis < 3; ++axis) {
      double n = 0;
      for (int c = 0; c < 3; ++c) n += matrix[axis*4+c]*matrix[axis*4+c];
      radiusScale = std::max(radiusScale, std::sqrt(n));
    }
    scale *= definition.normalize ? .25f :
        float(3.141592653589793*definition.radius*definition.radius*radiusScale*radiusScale);
    if (definition.finiteSphere)
      light.radius = std::max(float(definition.radius * radiusScale), 1e-6f);
  }
  for (float& c : light.intensity) c *= scale;
  if (light.cameraVisible && light.type == LightType::Rectangle) {
    // Emitted radiance over the record intensity without the texture mean
    // (the shader divides by the texture's own mean). UsdLux normalize
    // divides radiance by the emitter area.
    const double cx = double(light.axisU[1]) * light.axisV[2] - double(light.axisU[2]) * light.axisV[1];
    const double cy = double(light.axisU[2]) * light.axisV[0] - double(light.axisU[0]) * light.axisV[2];
    const double cz = double(light.axisU[0]) * light.axisV[1] - double(light.axisU[1]) * light.axisV[0];
    const double area = 4 * std::sqrt(cx * cx + cy * cy + cz * cz);
    int channel = 0;
    for (int c = 1; c < 3; ++c)
      if (light.intensity[c] > light.intensity[channel]) channel = c;
    const double record = double(light.intensity[channel]) / std::max(1e-20, double(definition.cameraMean[channel]));
    double radiance = definition.cameraRadiance[channel];
    if (definition.normalize && area > 1e-20) radiance /= area;
    light.cameraScale = record > 0 ? float(radiance / record) : 0.f;
  }
  return light;
}

inline void transformDome(Dome& dome, const double* matrix) {
  if (!dome.enabled) return;
  // USD/OpenEXR maps center to +Z and increasing longitude toward -X.
  // Remove scale while retaining the authored world orientation.
  for (int row = 0; row < 3; ++row) {
    const int axis = row == 0 ? 2 : row == 1 ? 1 : 0;
    double length = 0;
    for (int c = 0; c < 3; ++c) length += matrix[4*axis+c]*matrix[4*axis+c];
    length = std::sqrt(length);
    if (!std::isfinite(length) || length < 1e-12)
      throw std::runtime_error("Invalid dome transform: " + dome.path);
    for (int c = 0; c < 3; ++c)
      dome.rotation[row][c] = float(matrix[4*axis+c]/length)*(row == 2 ? -1.f : 1.f);
  }
  // OVRTX parity: for a dome whose texture:format is authored "latlong", RTX
  // puts the pole on the dome's local +Z and the image centre toward local
  // -X, whatever the stage up axis; "automatic" keeps the UsdLux/Storm +Y
  // pole. Lite renders the same OVRTX stages as RTX, so it follows it
  // (usd-render-harness dome_textured 0.115 -> 0.028, luxtest lights/dome
  // 0.31 -> 0.007; Moore Lane, "automatic", keeps 0.102 where +Z gave 0.109).
  // OVR_DOME_POLE=y keeps the +Y frame for every dome.
  static const bool usdluxPole = [] {
    const char* pole = std::getenv("OVR_DOME_POLE");
    return pole && (pole[0] == 'y' || pole[0] == 'Y') && pole[1] == '\0';
  }();
  if (!usdluxPole && dome.explicitLatlong) {
    for (int c = 0; c < 3; ++c) {
      dome.rotation[0][c] = -float(matrix[c]);
      dome.rotation[1][c] = float(matrix[8 + c]);
      dome.rotation[2][c] = float(matrix[4 + c]);
    }
    for (int row = 0; row < 3; ++row) {
      double n = 0;
      for (int c = 0; c < 3; ++c) n += double(dome.rotation[row][c]) * dome.rotation[row][c];
      n = std::sqrt(n);
      for (int c = 0; c < 3; ++c) dome.rotation[row][c] = float(dome.rotation[row][c] / n);
    }
  }
  for (int a = 0; a < 3; ++a) for (int b = 0; b < a; ++b) {
    float product = 0;
    for (int c = 0; c < 3; ++c) product += dome.rotation[a][c]*dome.rotation[b][c];
    if (std::abs(product) > 1e-3f)
      throw std::runtime_error("Sheared dome transform: " + dome.path);
  }
}
} // namespace ovr::lighting
