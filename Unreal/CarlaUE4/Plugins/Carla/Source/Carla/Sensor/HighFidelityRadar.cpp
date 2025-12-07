// Copyright (c) 2023 Technische Universitaet Muenchen, Chair of Automotive Technology

// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include <PxScene.h>

#include "Carla.h"
#include "Carla/Sensor/HighFidelityRadar.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Kismet/KismetMathLibrary.h"
#include "Runtime/Core/Public/Async/ParallelFor.h"
#include <DrawDebugHelpers.h>

#include "carla/geom/Math.h"

using namespace radarsensorauxilaries;

std::vector<RadarMaterialLookup::LookupEntry> RadarMaterialLookup::table 
    = std::vector<RadarMaterialLookup::LookupEntry>();

FCriticalSection RadarMaterialLookup::table_mutex;

RadarMaterialLookup::RadarMaterialLookup(){}

void RadarMaterialLookup::addMaterial(int target_id, float frequency, 
    RadarMaterial* material){
  table_mutex.Lock();
    table.push_back({material, target_id, frequency});
  table_mutex.Unlock();
}

void RadarMaterialLookup::removeMaterial(int target_id){
  table_mutex.Lock();
  for(size_t i = 0; i < table.size(); i++){
    if(table[i].target_id == target_id){
      table.erase(table.begin() + i);
      break;
    }
  }
  table_mutex.Unlock();
}

RadarMaterial* RadarMaterialLookup::getMaterial(int target_id, float frequency){
  for(size_t i = 0; i < table.size(); i++){
    if((table[i].target_id == target_id) 
      && (table[i].frequency == frequency)){
        return table[i].material;
    }
  }
  return nullptr;
}

PhongMaterial::PhongMaterial():specular(0.9f), specular_exponent(12), 
    diffuse(0.1f), ambient(0.1f){}

PhongMaterial::PhongMaterial(float specular, int specular_exponent, 
    float diffuse, float ambient) : specular(specular), 
    specular_exponent(specular_exponent), diffuse(diffuse), ambient(ambient){}

float PhongMaterial::getNormedReflectionIntensity(FVector normal, FVector incoming_ray,
  FVector reflection_ray, FVector outgoing_ray){
  float diffuse_intensity = diffuse * FVector::DotProduct(incoming_ray, normal);
  float specular_dot_product = FVector::DotProduct(outgoing_ray, reflection_ray);
  for(size_t i = 1; i < specular_exponent; i++){
    specular_dot_product *= specular_dot_product;
  }
  float specular_intensity = specular * specular_dot_product;
  diffuse_intensity = diffuse_intensity > 0.0f ? diffuse_intensity : 0.0f;
  specular_intensity = specular_intensity > 0.0f ? specular_intensity : 0.0f;
  //UE_LOG(LogTemp, Warning, 
  //   TEXT("Phong_Reflection: parameters spec %f, scatter %f | specular %f %f, diffuse %f"),
  //   specular, diffuse,
  //   specular_dot_product, specular_intensity, diffuse_intensity);
  return specular_intensity + diffuse_intensity + ambient;
}

void GainFromTechnicalSheet::loadGain(FString input){
  //input description: measurements are split by "&", vector components by ","
  //the order is crucial (order corresponds to the attribute order top to bottom)
  TArray<FString> measurements = TArray<FString>();
  int input_elements = input.ParseIntoArray(measurements, TEXT("&")  , true);
  if(input_elements < 6){
    UE_LOG(LogTemp, Warning, TEXT("not enough input for Gain : %s"), 
        *input);
    return;
  }
  TArray<FString> temp = TArray<FString>();
  measurements[0].ParseIntoArray(temp, TEXT(",") , true);
  MeasurementCenter = FVector2D(FCString::Atof(*temp[0]),
      FCString::Atof(*temp[1]) * M2CM);
  temp.Reset(0);
  measurements[1].ParseIntoArray(temp, TEXT(",")  , true);
  Measurement1 = FVector2D(FCString::Atof(*temp[0]), 
      FCString::Atof(*temp[1]) * M2CM);
  temp.Reset(0);
  measurements[2].ParseIntoArray(temp, TEXT(",")  , true);
  Measurement2 = FVector2D(FCString::Atof(*temp[0]), 
      FCString::Atof(*temp[1]) * M2CM);
  temp.Reset(0);
  measurements[3].ParseIntoArray(temp, TEXT(",")  , true);
  LobeMeasurementCenter = FVector2D(FCString::Atof(*temp[0]), 
      FCString::Atof(*temp[1]));
  temp.Reset(0);
  measurements[4].ParseIntoArray(temp, TEXT(",")  , true);
  LobeMeasurement1 = FVector2D(FCString::Atof(*temp[0]), 
      FCString::Atof(*temp[1]));
  temp.Reset(0);
  measurements[5].ParseIntoArray(temp, TEXT(","), true);
  LobeMeasurement2 = FVector2D(FCString::Atof(*temp[0]), 
      FCString::Atof(*temp[1]));
  temp.Reset(0);
  UE_LOG(LogTemp, Warning, TEXT("Gain import: %s: %s, %s, %s, %s, %s, %s"), 
        *input, *(MeasurementCenter.ToString()), *(Measurement1.ToString()),
        *(Measurement2.ToString()), *(LobeMeasurementCenter.ToString()),
        *(LobeMeasurement1.ToString()), *(LobeMeasurement2.ToString()));
}

float GainFromTechnicalSheet::getGain(float azimuth, float elevation, float max_range){
  //check where the angle is set:
  const float abs_azimuth = azimuth < 0.0f ? -1.0f * azimuth : azimuth;
  float max_distance_to_sense = 0.0f;
  float lobewidth = 180.0f;
  /*if(abs_azimuth < 40.0f){
    max_distance_to_sense = (((40.0f - abs_azimuth) / 40.0f) * 100.0f) 
        - ((abs_azimuth / 40.0f) * 72.0f);
  }
  else if(abs_azimuth < 60.0f){
    max_distance_to_sense = (((20.0f - (abs_azimuth - 40.0f)) / 20.0f) * 72.0f) 
        - (((abs_azimuth - 40.0f) / 20.0f) * 36.0f);
  }*/
  // calculating Gain from measurements
  if(abs_azimuth < Measurement1.X){
    max_distance_to_sense = linearInterpolation(MeasurementCenter, 
        Measurement1, abs_azimuth);
  }
  else if(abs_azimuth < Measurement2.X){
    max_distance_to_sense = linearInterpolation(Measurement1, 
        Measurement2, abs_azimuth);
  }
  // calculating lobe influence
  if(abs_azimuth < LobeMeasurement1.X){
    lobewidth = linearInterpolation(LobeMeasurementCenter, 
        LobeMeasurement1, abs_azimuth);
  }
  else if(abs_azimuth < LobeMeasurement2.X){
    lobewidth = linearInterpolation(LobeMeasurement1, 
        LobeMeasurement2, abs_azimuth);
  }
  float lobe_factor = UKismetMathLibrary::Cos(
      FMath::DegreesToRadians(abs_azimuth * (360.0f / lobewidth)));
  lobe_factor *= lobe_factor < 0.0f ? -1.0f : 1.0f;
  if(max_distance_to_sense < 0.0f || lobe_factor < 0.0f){
    UE_LOG(LogTemp, Warning, TEXT("Gain below zero: %f, lobe %f"), 
      max_distance_to_sense, lobe_factor);
  }
  return max_distance_to_sense * max_distance_to_sense * lobe_factor 
      / (max_range * max_range);
}

float GainFromTechnicalSheet::linearInterpolation(
    FVector2D& ref1, FVector2D& ref2, float x){
  return ref1.Y + ((x - ref1.X) * ((ref2.Y - ref1.Y) / (ref2.X - ref1.X)));
}

float EffectiveSurfacePlane::getEffectiveSurface(float azimuth_degree,
    float elevation_degree, float surface_size){
  return surface_size * UKismetMathLibrary::Cos(
      FMath::DegreesToRadians(azimuth_degree))
      * UKismetMathLibrary::Cos(FMath::DegreesToRadians(elevation_degree));
}

void HammingWindow::createWindow(int NewN){
    this->N = NewN;
    window_zero = std::vector<float>((2 * N) + 1, 1.0f);
    window_half = std::vector<float>((2 * N) + 1, 1.0f);
    window_one = std::vector<float>((2 * N) + 1, 1.0f);
    const float N_i = 0.5f * UKismetMathLibrary::GetPI() / ((float) N);
    // iterate over the "columns" with index n and update window:
    FString debug_window_output = "";
    for(size_t n = 0; n <= 2*N; n++){
        float n_f = ((float) n) - ((float) N);
        float filter_value_zero = alpha + ((1.0f - alpha)
                * UKismetMathLibrary::Cos((n_f + 0.5f) *N_i));
        float filter_value_half = alpha + ((1.0f - alpha)
                * UKismetMathLibrary::Cos(n_f * N_i));
        float filter_value_one = alpha + ((1.0f - alpha)
                * UKismetMathLibrary::Cos((n_f - 0.5f) *N_i));
        window_zero[n] = filter_value_zero;
        window_half[n] = filter_value_half;
        window_one[n] = filter_value_one;
        debug_window_output += FString::SanitizeFloat(filter_value_half) 
            + ", ";
    }
    UE_LOG(LogTemp, Warning, TEXT("window generated : %s"), *debug_window_output);
}

FVector HammingWindow::getWindowEntry(int n){
  return FVector(
    window_zero.at(n + N),
    window_half.at(n + N),
    window_one.at(n + N)
  );
}

float HammingWindow::getInverse(float y){
  float x = (y / (2.0 * UKismetMathLibrary::GetPI() * 0.54)) - 0.54;
  x *= 1.0f / 0.46;
  x = UKismetMathLibrary::Acos(x);
  x *= 0.5f * ((float)N) / UKismetMathLibrary::GetPI();
  return x;
}


RadarCubic::RadarCubic(WindowFunction* BlurFunction) : BlurFunction(BlurFunction){
    nonzero_cubic_entries = std::vector<CubicEntry>();
    nonzero_window_weights = std::vector<BinWindowWeights>();
    HorizontalFOV = 45.0f;
    VerticalFOV = 30.0f;
    MaxRange = 200.0f * M2CM;
    MinVelocity = -200.0f * M2CM;
    MaxVelocity = 200.0f * M2CM;
    HorizontalResolution = 1.0f;
    VerticalResolution = 5.0f;
    RangeResolution = 5.0f * M2CM;
    VelocityResolution = 10.0f * M2CM;
    updateCubic();
    N = 3;
    BlurFunction->createWindow(N);
}

RadarCubic::~RadarCubic(){
  nonzero_cubic_entries.clear();
  nonzero_cubic_entries.shrink_to_fit();
  nonzero_window_weights.clear();
  nonzero_window_weights.shrink_to_fit();
}

void RadarCubic::setHorizontalFOV(float NewHorizontalFOV){
    HorizontalFOV = NewHorizontalFOV;
    updateCubic();
}
void RadarCubic::setVerticalFOV(float NewVerticalFOV){
    VerticalFOV = NewVerticalFOV;
    updateCubic();
}
void RadarCubic::setMaxRange(float NewMaxRange){
    MaxRange = NewMaxRange;
    updateCubic();
}
void RadarCubic::setMinVelocity(float NewMinVelocity){
    MinVelocity = NewMinVelocity;
    updateCubic();
}
void RadarCubic::setMaxVelocity(float NewMaxVelocity){
    MaxVelocity = NewMaxVelocity;
    updateCubic();
}
// Get & Set for cubic resolution
void RadarCubic::setHorizontalResolution(float NewHorizontalResolution){
    HorizontalResolution = NewHorizontalResolution;
    updateCubic();
}
void RadarCubic::setVerticalResolution(float NewVerticalResolution){
    VerticalResolution = NewVerticalResolution;
    updateCubic();
}
void RadarCubic::setRangeResolution(float NewRangeResolution){
    RangeResolution = NewRangeResolution;
    updateCubic();
}
void RadarCubic::setVelocityResolution(float NewVelocityResolution){
    VelocityResolution = NewVelocityResolution;
    updateCubic();
}
// returns general information about the cubic
int RadarCubic::getCubicSize(){
    return nonzero_cubic_entries.size();
}
int RadarCubic::getHorizontaleSize(){return HorizontalCellCount;}
int RadarCubic::getVerticalSize(){return VerticalCellCount;}
int RadarCubic::getRangeSize(){return RangeCellCount;}
int RadarCubic::getVelocitySize(){return VelocityCellCount;}

int RadarCubic::getHorizontalIndex(float azimuth){
  //mapping to start at 0
  float mapped_azimuth = (azimuth + (0.5f * HorizontalCubicRange)); 
  //index calculation
  int index = (int)(mapped_azimuth / HorizontalResolution); 
  //check boundaries
  return ((index >= 0) && (index < HorizontalCellCount)) ? index : -1; 
}
int RadarCubic::getVerticalIndex(float elevation){
  //mapping to start at 0
  float mapped_elevation = (elevation + (0.5f * VerticalCubicRange));
  //index calculation
  int index = (int)(mapped_elevation / VerticalResolution);
  //check boundaries
  return ((index >= 0) && (index < VerticalCellCount)) ? index : -1;
}
int RadarCubic::getAngleIndex(float azimuth, float elevation){
  return getAngleHash(getVerticalIndex(elevation), 
      getHorizontalIndex(azimuth));
}
int RadarCubic::getRangeIndex(float range){
  int index = (int)(range / RangeResolution);//index calculation
  return (index >= 0) && (index < RangeCellCount) ? index : -1;//check boundaries
}
int RadarCubic::getVelocityIndex(float velocity){
  float mapped_velocity = (velocity - MinVelocity);// mapping to start at 0
  int index =  mapped_velocity / VelocityResolution;// index calculation
  return (index >= 0) && (index < VelocityCellCount) ? index : -1;//check boundaries
}
int RadarCubic::getAngleHash(int elevation_index, int azimuth_index){
  // Hash Layers: First Layer is azimuth, Second Layer Elevation
  return ((elevation_index * HorizontalCellCount)
      + azimuth_index);
}
int RadarCubic::getCubicHash(int velocity_index, int range_index,
    int elevation_index, int azimuth_index){
  return getCubicHash(velocity_index, range_index, 
      getAngleHash(elevation_index, azimuth_index));
}
int RadarCubic::getCubicHash(int velocity_index, int range_index,
        int angle_index){
    int hash = angle_index; //getting first to layers of the hash
    // third layer is range, fourth layer is velocity
    hash += range_index * VerticalCellCount * HorizontalCellCount;
    hash += velocity_index * RangeCellCount * VerticalCellCount * HorizontalCellCount;
    return hash;
}

void RadarCubic::setWindowFunction(WindowFunction* NewBlurFunction){
  this->BlurFunction = NewBlurFunction;
  BlurFunction->createWindow(N);
}
void RadarCubic::setBlurWidth(int NewN){
  this->N = NewN;
  BlurFunction->createWindow(N);
}

void RadarCubic::addRayCastingHit(float intensity, float velocity, float range,
    float elevation, float azimuth, uint8_t tag,  bool direct_hit, 
    int actor_id, bool use_window){
  /*UE_LOG(LogTemp, Warning, 
      TEXT("updating cubic: i: %f, v: %f, r: %f, r: %f, az: %f, dtft: %d"),
      intensity, velocity, range, elevation, azimuth, use_window);*/
  int velocity_index = getVelocityIndex(velocity);
  int range_index = getRangeIndex(range);
  int elevation_index = getVerticalIndex(elevation);
  int azimuth_index = getHorizontalIndex(azimuth);
  // catch szenarios where indices are out of cubic bounds
  if(!inCubic(velocity_index, range_index, elevation_index, azimuth_index)){
    /*UE_LOG(LogTemp, Warning, 
      TEXT("not added to cubic due to entries out of cubic: %d, %d, %d, %d, %f"),
      velocity_index, range_index, elevation_index, azimuth_index, intensity);*/
    return;
  }
  added_entries++; //Debug only 
  added_below_zero += intensity < 0.0f ? 1 : 0;//Debug only
  // check if the current entry is already registered
  int hash = getCubicHash(velocity_index, range_index,
            elevation_index, azimuth_index);
  auto it = std::find_if(nonzero_cubic_entries.begin(),
            nonzero_cubic_entries.end(), 
            [hash](CubicEntry const& entry){
              return entry.detection_index == hash;
            });
  bool exists_in_cubic = (it != nonzero_cubic_entries.end());
  if(exists_in_cubic){ // adding to existing entry
    int index = it - nonzero_cubic_entries.begin();
    //switch between applying window function or not
    if(use_window){
      addHitToCubicEntryWithWindow(intensity, velocity, range, 
          elevation, azimuth, index, tag, direct_hit, actor_id);      
    }
    else{  // simply adding hit at the respective position
      //UE_LOG(LogTemp, Warning, TEXT("updating cubic executed %d"), added_entries);
      // adding hit to cubic
      addHitToCubicEntry(intensity, velocity, range, elevation, 
          azimuth, index, tag, direct_hit, actor_id);
    }
  }
  else{// if entry does not jet exist, create that entry
    nonzero_cubic_entries.push_back({
      velocity,
      azimuth,
      elevation,
      range,
      intensity,
      hash,
      tag,
      direct_hit,
      actor_id
    });
    if(use_window){
      nonzero_window_weights.push_back(
          getWindowInterpolationWeights(velocity, range, elevation, azimuth)
      );
    }
  }
}
void RadarCubic::addHitToCubicEntry(float intensity, float velocity, float range,
          float elevation, float azimuth, int index, uint8_t tag, 
          bool direct_hit, int actor_id){
  const float w_sum = nonzero_cubic_entries[index].intensity + intensity;
  const float old_w = nonzero_cubic_entries[index].intensity / w_sum;
  const float new_w = intensity / w_sum;
  nonzero_cubic_entries[index].intensity += intensity;
  nonzero_cubic_entries[index].range = 
      (nonzero_cubic_entries[index].range * old_w) + 
      (range * new_w);
  nonzero_cubic_entries[index].velocity = 
      (nonzero_cubic_entries[index].velocity * old_w) + 
      (velocity * new_w);
  nonzero_cubic_entries[index].azimuth = 
      (nonzero_cubic_entries[index].azimuth * old_w) + 
      (azimuth * new_w);
  nonzero_cubic_entries[index].elevation = 
      (nonzero_cubic_entries[index].elevation * old_w) + 
      (elevation * new_w);
  nonzero_cubic_entries[index].tag =  
      (tag >= nonzero_cubic_entries[index].tag) 
      ? tag : nonzero_cubic_entries[index].tag;
  nonzero_cubic_entries[index].direct_hit = 
      nonzero_cubic_entries[index].direct_hit || direct_hit;
}

void RadarCubic::addHitToCubicEntryWithWindow(float intensity, float velocity, 
    float range, float elevation, float azimuth, int index, uint8_t tag, 
    bool direct_hit, int actor_id){
  const float w_sum = nonzero_cubic_entries[index].intensity + intensity;
  const float old_w = nonzero_cubic_entries[index].intensity / w_sum;
  const float new_w = intensity / w_sum;
  nonzero_cubic_entries[index].intensity += intensity;
  nonzero_cubic_entries[index].tag = (tag >= nonzero_cubic_entries[index].tag) 
      ? tag :  nonzero_cubic_entries[index].tag;
  BinWindowWeights new_weights = 
      getWindowInterpolationWeights(velocity, range, elevation, azimuth);
  nonzero_window_weights[index].w_zero *= old_w;
  nonzero_window_weights[index].w_half *= old_w;
  nonzero_window_weights[index].w_one *= old_w;
  nonzero_window_weights[index].w_zero += new_w * new_weights.w_zero;
  nonzero_window_weights[index].w_half += new_w * new_weights.w_half;
  nonzero_window_weights[index].w_one += new_w * new_weights.w_one;
  const float v = VelocityResolution * 
      UKismetMathLibrary::FFloor(velocity / VelocityResolution);
  const float r = RangeResolution * 
      UKismetMathLibrary::FFloor(range / RangeResolution);
  const float e = VerticalResolution * 
      UKismetMathLibrary::FFloor(elevation / VerticalResolution);
  const float a = HorizontalResolution * 
      UKismetMathLibrary::FFloor(azimuth / HorizontalResolution);
  
  const FVector4 w_zero = nonzero_window_weights[index].w_zero;
  const FVector4 w_half = nonzero_window_weights[index].w_half;
  const FVector4 w_one = nonzero_window_weights[index].w_one;

  nonzero_cubic_entries[index].velocity = v * w_zero.X + 
      ((v + 0.5f * VelocityResolution)  * w_half.X) + 
      (v + VelocityResolution) * w_one.X;
  nonzero_cubic_entries[index].range = r * w_zero.Y + 
      ((r + 0.5f * RangeResolution)  * w_half.Y) + 
      (r + RangeResolution) * w_one.Y;
  nonzero_cubic_entries[index].elevation = e * w_zero.Z + 
      ((e + 0.5f * VerticalResolution)  * w_half.Z) + 
      (e + VerticalResolution) * w_one.Z;
  nonzero_cubic_entries[index].azimuth = a * w_zero.W + 
      ((a + 0.5f * HorizontalResolution)  * w_half.W) + 
      (a + HorizontalResolution) * w_one.W;  
  nonzero_cubic_entries[index].tag =  
      (tag >= nonzero_cubic_entries[index].tag) 
      ? tag : nonzero_cubic_entries[index].tag;
  nonzero_cubic_entries[index].direct_hit = 
      nonzero_cubic_entries[index].direct_hit || direct_hit;
}

void RadarCubic::clearCubic(){
  UE_LOG(LogTemp, Warning, TEXT("clearing Cubic"));
  nonzero_cubic_entries.clear();
  nonzero_window_weights.clear();
  added_entries = 0;
  added_below_zero = 0;
}

void RadarCubic::updateCubic(){
    // updating the cubic size parameters
    HorizontalCellCount = (int) UKismetMathLibrary::FCeil(
            HorizontalFOV / HorizontalResolution);
    VerticalCellCount = (int) UKismetMathLibrary::FCeil(VerticalFOV /
             VerticalResolution);
    RangeCellCount = (int) UKismetMathLibrary::FCeil(MaxRange / 
            RangeResolution);
    VelocityCellCount = (int) UKismetMathLibrary::FCeil(
            (MaxVelocity - MinVelocity) / VelocityResolution);
    HorizontalCubicRange = HorizontalResolution * (float)HorizontalCellCount;
    VerticalCubicRange = VerticalResolution * (float)VerticalCellCount;
     UE_LOG(LogTemp, Warning, 
        TEXT("Current Cubic Entries: %d | %d."),
        HorizontalCellCount * VerticalCellCount 
        * RangeCellCount * VelocityCellCount,
        max_cubic_size);
    //createCubicEntries();
}

CubicEntry& RadarCubic::getCubicEntry(int index){
  return (index >= 0) && (index < nonzero_cubic_entries.size()) 
      ? nonzero_cubic_entries[index] : NonexistentEntry;
}

int RadarCubic::getNonzeroEntries(){
  int nonzeros = 0;
  for(size_t i = 0; i < nonzero_cubic_entries.size(); i++){
    nonzeros += (nonzero_cubic_entries[i].intensity > 0) ? 1 : 0;
  }
  return nonzeros;
}
BinWindowWeights RadarCubic::getWindowInterpolationWeights(float velocity, 
    float range, float elevation, float azimuth){
  FVector4 n = FVector4(
        (velocity - MinVelocity) / VelocityResolution,
        range / RangeResolution,
        (elevation + (0.5f * VerticalFOV)) / VerticalResolution,
        (azimuth + (0.5f * HorizontalFOV)) / HorizontalResolution
  );
  FVector4 n_floor = FVector4(
      UKismetMathLibrary::FFloor(n.X),
      UKismetMathLibrary::FFloor(n.Y),
      UKismetMathLibrary::FFloor(n.Z),
      UKismetMathLibrary::FFloor(n.W)
  );
  FVector4 w_zero = n - n_floor;
  FVector4 w_one = FVector4(1.0f, 1.0f, 1.0f, 1.0f) - w_zero;
  for(size_t i = 0; i < 4; i++){
      // if zero or one is smaller then 0.5: take the weight
      // else dump the value (write 0.0f)
      w_zero[i] = w_zero[i] > 0.5f ? 0.0f : 1.0f - (2.0f * w_zero[i]);
      w_one[i] = w_one[i] > 0.5f ? 0.0f : 1.0f - (2.0f * w_one[i]);
  }
  FVector4 w_half = FVector4(1.0f, 1.0f, 1.0f, 1.0f) - (w_zero + w_one);
  BinWindowWeights weights = {w_zero, w_half, w_one};
  return weights;
}

bool RadarCubic::inCubic(int velocity_index, int range_index, int elevation_index, 
    int azimuth_index){
  const bool in_velocity_bound = (velocity_index >= 0) 
      && (velocity_index < VelocityCellCount);
  const bool in_range_bound = (range_index >= 0) 
      && (range_index < RangeCellCount);
  const bool in_azimuth_bound = (azimuth_index >= 0) 
      && (azimuth_index < HorizontalCellCount);
  const bool in_elevation_bound = (elevation_index >= 0) 
      && (elevation_index < VerticalCellCount);
  bool in_cubic = (in_velocity_bound) && (in_range_bound) && (in_azimuth_bound)
      && (in_elevation_bound);
  return in_cubic;
}

RadarRayAttachement::RadarRayAttachement():
    static_part({FVector(1.0f, 0.0f, 0.0f), 1.0f, 0.0f, 0.0f, 0.0f}),
    dynamic_part({0, 0.0f, 0.0f, 0.0f}),
    hit_data(
      {FVector(1.0f, 0.0f, 0.0f), FVector(1.0f, 0.0f, 0.0f),
      FVector(1.0f, 0.0f, 0.0f), FVector(1.0f, 0.0f, 0.0f),
      FVector(1.0f, 0.0f, 0.0f), false, 0.0f,
      FVector(1.0f, 0.0f, 0.0f), 0, 0, nullptr}){};

void RadarRayAttachement::SetStaticPart(FVector direction, 
    float intensity, float azimuth, float elevation, float respective_surface){
  this->static_part.starting_direction = direction;
  this->static_part.intensity = intensity;
  this->static_part.azimuth = azimuth;
  this->static_part.elevation = elevation;
  this->static_part.respective_surface = respective_surface;
}

void RadarRayAttachement::registerHit(const FHitResult& hit, 
    const UCarlaEpisode& episode){
  dynamic_part.hit_count++;
  dynamic_part.distance += hit.Distance;
  hit_data.hit_point = hit.ImpactPoint;
  hit_data.hit_normal = hit.ImpactNormal;
  hit_data.hit_incoming_direction = (hit.TraceStart - hit.ImpactPoint).GetSafeNormal();
  const TWeakObjectPtr<AActor> HittedActor = hit.Actor;
  // calculate the reflected ray
  const float normal_projection_length = 2.0f * 
      FVector::DotProduct(hit_data.hit_normal, hit_data.hit_incoming_direction);
  hit_data.reflection_direction = (normal_projection_length * hit_data.hit_normal)
     - hit_data.hit_incoming_direction;
  hit_data.hitted_actor_reference = HittedActor.Get();
  hit_data.actor_id = 0;
  hit_data.actor_tag = (uint8_t)carla::rpc::CityObjectLabel::Other;
  const FCarlaActor* target = 
      episode.FindCarlaActor(hit_data.hitted_actor_reference);
  
  if(target){    
    // calculating the velocity at hit position (rigid body physics)
    const FVector target_shift_velocity = target->GetActorVelocity();
    const FVector target_angular_velocity = target->GetActorAngularVelocity();
    const FVector rigid_body_velocity = target_shift_velocity + 
    target_angular_velocity.CrossProduct(
      target_angular_velocity,
      hit_data.hit_point - target->GetActorGlobalLocation());
    // be aware that incoming direction points away from HittedActor
    dynamic_part.relative_velocity += 
        FVector::DotProduct(hit_data.hit_incoming_direction,
            hit_data.actor_velocity - rigid_body_velocity);
    hit_data.actor_velocity = rigid_body_velocity; 
    hit_data.actor_id = target->GetActorId();
    // get the smallest tag assigned
    for(auto& tag : target->GetActorInfo()->SemanticTags){
      uint8_t current_tag = static_cast<uint8_t>(tag);
      hit_data.actor_tag = (current_tag > hit_data.actor_tag) ?
          current_tag : hit_data.actor_tag;
    }
  }
  else{
    // simpler velocity handling:
    const FVector target_velocity = HittedActor->GetVelocity();
    // be aware that incoming direction points away from HittedActor
    dynamic_part.relative_velocity += 
        FVector::DotProduct(hit_data.hit_incoming_direction,
            hit_data.actor_velocity - target_velocity);
    hit_data.actor_velocity = target_velocity;
  }
  //UE_LOG(LogTemp, Warning, TEXT("ActorTag from Hit: %d"), hit_data.actor_tag);
}

FVector RadarRayAttachement::getReboundStart(){
  return hit_data.hit_point + hit_data.reflection_direction;
}

FVector RadarRayAttachement::getReboundEnd(float max_distance){
  return hit_data.hit_point 
      + (hit_data.reflection_direction * (max_distance - dynamic_part.distance));
}

FVector RadarRayAttachement:: getNormal(){
  return hit_data.hit_normal;
}

void RadarRayAttachement::updateIntensity(RadarMaterial* material){
  float new_coefficient = material->getNormedReflectionIntensity(hit_data.hit_normal,
      hit_data.hit_incoming_direction, hit_data.reflection_direction, 
      hit_data.hit_normal);
  dynamic_part.accumulated_reflection *= new_coefficient;
}

float RadarRayAttachement::getIntensity(){
  return dynamic_part.accumulated_reflection * static_part.intensity;
}

float RadarRayAttachement::getReturnWayIntensity(RadarMaterial* material){
  float return_coefficient = 
    material->getNormedReflectionIntensity(hit_data.hit_normal, 
        hit_data.hit_incoming_direction, hit_data.reflection_direction,
        hit_data.hit_incoming_direction);
  return return_coefficient *
    dynamic_part.accumulated_reflection * dynamic_part.accumulated_reflection
    * static_part.intensity;
}

float RadarRayAttachement::getDistance(){
  return dynamic_part.distance;
}

bool RadarRayAttachement::hitted(){
  return (dynamic_part.hit_count > 0);
}
bool RadarRayAttachement::hitted(int rebound){
  return (dynamic_part.hit_count > rebound);
}

void RadarRayAttachement::resetDynamicPart(){
  dynamic_part.hit_count = 0;
  dynamic_part.relative_velocity = 0.0f;
  dynamic_part.distance = 0.0f;
  dynamic_part.accumulated_reflection = 1.0f;
}

FVector RadarRayAttachement::getGlobalDirection(const FVector& XVector,
  const FVector& YVector, const FVector& ZVector){
  return ((static_part.starting_direction.X * XVector) 
    + (static_part.starting_direction.Y * YVector)
    + (static_part.starting_direction.Z * ZVector));
}

FActorDefinition ARadarMaterial::GetSensorDefinition(){

  FActorDefinition Definition = 
      UActorBlueprintFunctionLibrary::MakeGenericSensorDefinition(
      TEXT("other"),
      TEXT("radar_material"));

  FActorVariation Specular;
  Specular.Id = TEXT("specular");
  Specular.Type = EActorAttributeType::Float;
  Specular.RecommendedValues = { TEXT("0.1") };
  Specular.bRestrictToRecommended = false;

  FActorVariation SpecularExponent;
  SpecularExponent.Id = TEXT("specular_exponent");
  SpecularExponent.Type = EActorAttributeType::Float;
  SpecularExponent.RecommendedValues = { TEXT("1") };
  SpecularExponent.bRestrictToRecommended = false;

  FActorVariation Diffuse;
  Diffuse.Id = TEXT("diffuse");
  Diffuse.Type = EActorAttributeType::Float;
  Diffuse.RecommendedValues = { TEXT("0.1") };
  Diffuse.bRestrictToRecommended = false;

  FActorVariation Frequency;
  Diffuse.Id = TEXT("frequency");
  Diffuse.Type = EActorAttributeType::Float;
  Diffuse.RecommendedValues = { TEXT("77.0") };
  Diffuse.bRestrictToRecommended = false;
 
  Definition.Variations.Append({
    Specular,
    SpecularExponent,
    Diffuse,
    Frequency});

  return Definition;
}

ARadarMaterial::ARadarMaterial(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = false;
  table = rsaux::RadarMaterialLookup();
}

ARadarMaterial::~ARadarMaterial(){
  table.removeMaterial(parent_id);
}

void ARadarMaterial::Set(const FActorDescription &Description)
{
  Super::Set(Description);
  float Specular = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
      "specular",
      Description.Variations,
      0.1f);
  float SpecularExponent = 
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
        "specular_exponent",
        Description.Variations,
        1);
  float Diffuse = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
      "diffuse",
      Description.Variations,
      0.1f);
  frequency = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
      "frequency",
      Description.Variations,
      77.0f);
  material = new rsaux::PhongMaterial(Specular, SpecularExponent, Diffuse, 0.0f);
  if(parent_id >= 0){
    // if parent_id has been set already:
    table.addMaterial(parent_id, frequency, material);
  }
}

void ARadarMaterial::SetOwner(AActor *Owner)
{
  Super::SetOwner(Owner);
  const FCarlaActor* parent = 
      GetEpisode().FindCarlaActor(Owner);
  if(parent){
    parent_id = parent->GetActorId();
  } 
  if(material){
    // if material has been set already:
    table.addMaterial(parent_id, frequency, material);
  }
}

FActorDefinition AHighFidelityRadar::GetSensorDefinition(){
  return UActorBlueprintFunctionLibrary::MakeRadarDefinition();
}

AHighFidelityRadar::AHighFidelityRadar(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = true;
  RandomEngine = CreateDefaultSubobject<URandomEngine>(TEXT("RandomEngine"));
  TraceParams = FCollisionQueryParams(FName(TEXT("Laser_Trace")), true, this);
  TraceParams.bTraceComplex = true;
  TraceParams.bReturnPhysicalMaterial = false;
}

void AHighFidelityRadar::Set(const FActorDescription &ActorDescription)
{
  Super::Set(ActorDescription);
  UActorBlueprintFunctionLibrary::SetHighFidelityRadar(ActorDescription, this);
}

void AHighFidelityRadar::SetHorizontalFOV(float NewHorizontalFOV)
{
  if(NewHorizontalFOV > 0.0f){
    HorizontalFOV = NewHorizontalFOV;
    Cubic.setHorizontalFOV(HorizontalFOV);
    calculateAndUpdateRays();
  }
  else{    
    UE_LOG(LogTemp, Warning, TEXT("HorizontalFOV is negative, must be positive."));
  }    
}

void  AHighFidelityRadar::SetVerticalFOV(float NewVerticalFOV)
{
  if(NewVerticalFOV > 0.0f){
    VerticalFOV = NewVerticalFOV;
    Cubic.setVerticalFOV(VerticalFOV);
    calculateAndUpdateRays();
  }
  else{
    UE_LOG(LogTemp, Warning, TEXT("VerticalFOV is negative, must be positive."));
  }
}

void AHighFidelityRadar::SetRange(float NewRange)
{
  if(NewRange > 0.0f){
    MaxRange = NewRange;
    Cubic.setMaxRange(MaxRange);
    calculateAndUpdateRays();
  }
  else{
    UE_LOG(LogTemp, Warning, TEXT("MaxRange is negative, must be positive."));
  }
}
void AHighFidelityRadar::SetMaxVelocity(float NewMaxVelocity)
{
  NewMaxVelocity *= KMH2MS;
  if(NewMaxVelocity > MinVelocity){
    MaxVelocity = NewMaxVelocity;
    Cubic.setMaxVelocity(MaxVelocity);
    calculateAndUpdateRays();
  }
  else{
    UE_LOG(LogTemp, Warning, 
        TEXT("New MaxVelocity %f is smaller than MinVelocity %f, must be greater."),
        NewMaxVelocity, MinVelocity);
  }
}

void AHighFidelityRadar::SetMinVelocity(float NewMinVelocity)
{
  NewMinVelocity *= KMH2MS;
  if(MaxVelocity > NewMinVelocity){
    MinVelocity = NewMinVelocity;
    Cubic.setMinVelocity(MinVelocity);
    calculateAndUpdateRays();
  }
  else{
    UE_LOG(LogTemp, Warning, 
        TEXT("New MinVelocity %f is greater than MaxVelocity %f, must be smaller."),
        NewMinVelocity, MaxVelocity);
  }
}

void AHighFidelityRadar::SetHorizontalResolution(float NewHorizontalResolution){
  HorizontalResolution = resolutionCheck(NewHorizontalResolution);
  Cubic.setHorizontalResolution(HorizontalResolution);
  calculateAndUpdateRays();
}
void AHighFidelityRadar::SetVerticalResolution(float NewVerticalResolution){
  VerticalResolution = resolutionCheck(NewVerticalResolution);
  Cubic.setVerticalResolution(VerticalResolution);
  calculateAndUpdateRays();
}

void AHighFidelityRadar::SetRangeResolution(float NewRangeResolution){
  RangeResolution = resolutionCheck(NewRangeResolution);
  Cubic.setRangeResolution(RangeResolution);
  calculateAndUpdateRays();
}

void AHighFidelityRadar::SetVelocityResolution(float NewVelocityResolution){
  VelocityResolution = resolutionCheck(NewVelocityResolution) * KMH2MS;
  Cubic.setVelocityResolution(VelocityResolution);
  calculateAndUpdateRays();
}

void AHighFidelityRadar::SetSensorArea(float NewSensorArea){    
  SensorArea = resolutionCheck(NewSensorArea);
}

void AHighFidelityRadar::SetMaxPointCloudSize(int NewMaxPointCloudSize){
  // if NewMaxPointCloudSize is not positive, set it to default
  MaxPointCloudSize = NewMaxPointCloudSize > 0 ? 
      NewMaxPointCloudSize : 20000;
}

void AHighFidelityRadar::SetMeasurementFrequency(float NewMeasurementFrequency)
{
  MeasurementFrequency = resolutionCheck(NewMeasurementFrequency);
}

void AHighFidelityRadar::SetRayResolution(float NewRayResolution){
  RayResolution = resolutionCheck(NewRayResolution);
  RealRayResolution.X = HorizontalResolution / UKismetMathLibrary::FCeil(
            HorizontalResolution / NewRayResolution);
  RealRayResolution.Y = VerticalResolution / UKismetMathLibrary::FCeil(
            VerticalResolution / NewRayResolution);
  calculateAndUpdateRays();
}

void AHighFidelityRadar::SetRayAntiAliasing(int NewRayAntiAliasing){
  RayAntiAliasing = resolutionCheck(NewRayAntiAliasing);
  calculateAndUpdateRays();
}

void AHighFidelityRadar::SetRayRebounces(int NewMaxRayReflection){  
  MaxRayReflection = rayCountCheck(NewMaxRayReflection);
}

void AHighFidelityRadar::SetDebugMode(bool on){
  DebugMode = on;
  UE_LOG(LogTemp, Warning, TEXT("Debug Mode set %d"), on);
}

void AHighFidelityRadar::ApplyThermalNoise(bool on){
  ThermalNoise = on;
}
void AHighFidelityRadar::SetThermalNoiseMean(float NewMean){
  ThermalNoiseMean = NewMean;
  // threshold is 89% of cummulative distribution of noise
  // hence here the 1 * std * std + mean
  DetectionThreshold = ThermalNoiseMean + (ThermalNoiseSTD * ThermalNoiseSTD);
}
void AHighFidelityRadar::SetThermalNoiseSTD(float NewSTD){
  ThermalNoiseSTD = NewSTD;
  // threshold is 89% of cummulative distribution of noise
  // hence here the 1 * std * std + mean
  DetectionThreshold = ThermalNoiseMean + (ThermalNoiseSTD * ThermalNoiseSTD);
}

void AHighFidelityRadar::SetDTFTError(bool on){
  ApplyDTFTError = on;
}
void AHighFidelityRadar::SetCFARNeighborhood(bool N_Neighbor){
  CFAR_N_Neighbour = N_Neighbor;
}
void AHighFidelityRadar::SetCFARRegion(bool N_Region){
  CFAR_N_Region = N_Region;
}

void AHighFidelityRadar::SetRCSInsteadOfIntensity(bool on){
  RCSInsteadOfIntensity = on;
}

void AHighFidelityRadar::SetSendCubic(bool on){
  SendCubic = on;
}

void AHighFidelityRadar::SetReturnMetrics(bool on){
  ReturnMetrics = on;
  UE_LOG(LogTemp, Warning, TEXT("Metrics set to: %d"), on);
  calculateAndUpdateRays();
}

void AHighFidelityRadar::SetRadarGainMeasurements(FString measurements){  
  UE_LOG(LogTemp, Warning, TEXT("starting gain measurements!"));
  gain->loadGain(measurements);
  UE_LOG(LogTemp, Warning, TEXT("finished gain measurements!"));
}

void AHighFidelityRadar::BeginPlay()
{
  Super::BeginPlay();

  PrevLocation = GetActorLocation();
}

void AHighFidelityRadar::PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaTime)
{
  UE_LOG(LogTemp, Warning, TEXT("metrics: %d with dt %f"),
      current_time_passed, DeltaTime);
  std::chrono::time_point<std::chrono::steady_clock> start = 
      std::chrono::steady_clock::now();
  if(current_time_passed == 0.0f){
    UE_LOG(LogTemp, Warning, TEXT("radar data reset!"));
    Data.Reset();
    Cubic.clearCubic();
  }
  if(DebugMode) UE_LOG(LogTemp, Warning, 
      TEXT("starting pre phys tick at sensor time %f with dt %f"),
      current_time_passed, DeltaTime);
  // updates the time used for this measurement
  current_time_passed += DeltaTime; 
  // checks if time step matches sensor frequency. If not so, throws warning
  const float ticks_per_frequency = 1.0f / (DeltaTime * MeasurementFrequency);
  const int floor_ticks_per_frequency = (int)ticks_per_frequency;
  if(((float)floor_ticks_per_frequency != ticks_per_frequency)
      || (ticks_per_frequency > 2.0f)){
    UE_LOG(LogTemp, Warning, 
        TEXT("time step does not match sensor frequency: sensor %f vs simulation %f"),
        MeasurementFrequency, (1.0f / DeltaTime));
  }
  TRACE_CPUPROFILER_EVENT_SCOPE(AHighFidelityRadar::PostPhysTick);  
  //if(DebugMode) drawFoV();

  if(DebugMode) UE_LOG(LogTemp, Warning, TEXT("calculating velocity"));
  //CalculateCurrentVelocity(DeltaTime);
  if(DebugMode) UE_LOG(LogTemp, Warning, TEXT("doing line traces"));
  DoLineTraces();
  UE_LOG(LogTemp, Warning, TEXT("current added cubic entries: %d, %d"),
      Cubic.added_entries, Cubic.added_below_zero);
  /*if(ThermalNoise){
    UE_LOG(LogTemp, Warning, TEXT("Applying Thermal Noise"));
    Cubic.applyNoise(RandomEngine, ThermalNoiseMean, ThermalNoiseSTD, 
        DeltaTime * MeasurementFrequency);
  }*/
  if((current_time_passed * MeasurementFrequency) >= 1.0f){
    sendData();
    current_time_passed = 0.0f;
    UE_LOG(LogTemp, Warning, TEXT("radar data send! detection size: %d"),
        Data.GetDetectionCount());
    if(ReturnMetrics) printAndResetMetrics();
  }
  if(DebugMode) UE_LOG(LogTemp, Warning, 
      TEXT("finished!, current_time_passed %d"), current_time_passed);
  std::chrono::time_point<std::chrono::steady_clock> end = 
      std::chrono::steady_clock::now();
  if(TimeMeasurement){
    std::ofstream myfile;
    myfile.open ("timemeasure.txt", std::ios::app);
    myfile << "Elapsed time in seconds: "
      << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count()
      << " millisec " << " raycount: " << Rays.size() 
      << " rebounds: " << MaxRayReflection  << " DT: " << DeltaTime 
      << " DTFTError: "<< ApplyDTFTError <<" ThermalNoise: " 
      << ThermalNoise << " SendCubic: "<< SendCubic << "\n" ;
    myfile.close();
  }
}

void AHighFidelityRadar::CalculateCurrentVelocity(const float DeltaTime)
{
  const FVector RadarLocation = GetActorLocation();
  CurrentVelocity = (RadarLocation - PrevLocation) / DeltaTime;
  PrevLocation = RadarLocation;
}

void AHighFidelityRadar::DoLineTraces()
{
  TRACE_CPUPROFILER_EVENT_SCOPE(AHighFidelityRadar::SendLineTraces);
  //clear reflected and homecoming rays
  reflected_rays.clear();
  // get local coordinate system and position of the radar sensor in 
  // global coordinates
  const FVector& RadarLocation = GetActorLocation();
  const FVector& XVector = GetActorForwardVector();
  const FVector& YVector = GetActorRightVector();
  const FVector& ZVector = GetActorUpVector();
  const size_t ray_end_index = Rays.size();
  // reset the dynamic part of the rays (new cast, new results:D)
  for(size_t i = 0; i < ray_end_index; i++) {
    Rays[i].resetDynamicPart();
    Rays[i].hit_data.actor_velocity = CurrentVelocity;
  }

  // starting with the first raycast (direct hits, rays originate at sensor)
  FCriticalSection MutexRadarRaysFirstShot;
  GetWorld()->GetPhysicsScene()->GetPxScene()->lockRead();
  {
    TRACE_CPUPROFILER_EVENT_SCOPE(ParallelFor);
    ParallelFor(ray_end_index, [&](int32 idx) {
      TRACE_CPUPROFILER_EVENT_SCOPE(ParallelForTask);
      FHitResult FirstHit(ForceInit);
      // set max distance from sensor where a collision should be checked
      const float max_ray_distance = MaxRange;
      // ray direction derived via tranfering from sensor coord system to 
      // global coord system
      const FVector ray_direction = 
          Rays[idx].getGlobalDirection(XVector, YVector, ZVector);
      const FVector EndLocation = RadarLocation
        + (ray_direction * max_ray_distance);// end position of the ray
      // casting the ray
      const bool Hitted = GetWorld()->ParallelLineTraceSingleByChannel(
        FirstHit,
        RadarLocation,
        EndLocation,
        ECC_GameTraceChannel2,
        TraceParams,
        FCollisionResponseParams::DefaultResponseParam
      );      
      const TWeakObjectPtr<AActor> HittedActor = FirstHit.Actor;
      const bool hit = Hitted && HittedActor.Get();
      if(hit){        
          Rays[idx].registerHit(FirstHit, GetEpisode());
      }
      if(DebugMode && (debug_counter == 0)){ // debug only
        //draws the rays cast by sensor (red = no hit, green = hit)
        /*DrawDebugLine(GetWorld(), RadarLocation, hit ? FirstHit.ImpactPoint : EndLocation, 
          hit ? FColor(0,255,0) : FColor(255, 0,0), false, 1, 0, 10 ); // draws the casted ray
        if(hit){
          // drawing normal vector
          DrawDebugLine(GetWorld(), FirstHit.ImpactPoint, 
              FirstHit.ImpactPoint + (200.0f * FirstHit.ImpactNormal),
              FColor(0, 0,255), false, 1, 0, 10 ); 
          // drawing outgoing reflection vector
          DrawDebugLine(GetWorld(), FirstHit.ImpactPoint, 
              FirstHit.ImpactPoint + (200.0f * Rays[idx].hit_data.reflection_direction),
              FColor(255, 255,0), false, 1, 0, 10 ); 
        }*/
      }
    });
  }
  GetWorld()->GetPhysicsScene()->GetPxScene()->unlockRead();
  // Write the detections in the output structure by evaluating the cast results
  for(size_t i = 0; i < ray_end_index; i++){
    if (Rays[i].hitted()) {
      const float return_intensity = Rays[i].getReturnWayIntensity(
          getTargetMaterial(            
            Rays[i].hit_data.hitted_actor_reference,
            Rays[i].hit_data.actor_id,
            Rays[i].hit_data.actor_tag));
      const float return_distance = Rays[i].getDistance();
      const float azimuth = Rays[i].static_part.azimuth;
      const float elevation = Rays[i].static_part.elevation;
      const float velocity = Rays[i].dynamic_part.relative_velocity;
      const float sensor_surface = Rays[i].static_part.respective_surface;
      const uint8_t target_tag = Rays[i].hit_data.actor_tag;
      const int target_id = Rays[i].hit_data.actor_id;
      if(DebugMode) UE_LOG(LogTemp, Warning, TEXT("registering first ray hit %f %f %f %f %f"),
          azimuth, elevation, velocity, return_intensity, return_distance);
      // only register the detection of not a metric ray
      if(!ReturnMetrics || (ReturnMetrics && !metrics_only_ray[i]))
        registerDetection(return_intensity, 2.0f * return_distance,
              azimuth, elevation, velocity, sensor_surface,
              target_tag, true, target_id);
      reflected_rays.push_back(i);
      Rays[i].updateIntensity(getTargetMaterial(         
          Rays[i].hit_data.hitted_actor_reference,
          Rays[i].hit_data.actor_id,
          Rays[i].hit_data.actor_tag));
    }
  }
  if(ReturnMetrics) evaluateRayAccuracyMetric(0);


  //Handling rebounces ( a bit different than the first ray cast)
  for(int rebounces = 1; ((!reflected_rays.empty()) && rebounces <= MaxRayReflection);
      rebounces++){    
    const int rebound_ray_count = reflected_rays.size();
    // start line tracing for rebound rays
    FCriticalSection MutexRadarRaysRebounceShot;
    GetWorld()->GetPhysicsScene()->GetPxScene()->lockRead();
    {
      TRACE_CPUPROFILER_EVENT_SCOPE(ParallelFor);
      ParallelFor(rebound_ray_count, [&](int32 idx) {
        TRACE_CPUPROFILER_EVENT_SCOPE(ParallelForTask);
        FHitResult ReboundHit(ForceInit); // hit result structure for rebounf
        size_t ray_index = reflected_rays[idx]; // get ray index
        // casting ray
        const bool Hitted = GetWorld()->ParallelLineTraceSingleByChannel(
          ReboundHit,
          Rays[ray_index].getReboundStart(),
          Rays[ray_index].getReboundEnd(MaxRange),
          ECC_GameTraceChannel2,
          TraceParams,
          FCollisionResponseParams::DefaultResponseParam
        );
        // check hitted object
        const TWeakObjectPtr<AActor> HittedActor = ReboundHit.Actor;
        bool hit = Hitted && HittedActor.Get();
        if(hit) {
          Rays[ray_index].registerHit(ReboundHit, GetEpisode());
          // check line of sight towards sensor
          FHitResult LOSHit(ForceInit); // hit result structure
          const bool LOS_Hitted = GetWorld()->ParallelLineTraceSingleByChannel(
            LOSHit,
            ReboundHit.ImpactPoint,
            RadarLocation,
            ECC_GameTraceChannel2,
            TraceParams,
            FCollisionResponseParams::DefaultResponseParam
          );
          bool los_exists = !LOS_Hitted;// LOS if no hit occures
          // if hit, then the distance to the sensor should be in some 
          // relevant distance
          if(LOS_Hitted){ 
            los_exists = 
                FVector::DistSquared(RadarLocation, LOSHit.ImpactPoint)
                < LOSHitSqrDistanceThreshold;
          }
          Rays[ray_index].hit_data.line_of_sight_sensor = los_exists;
          Rays[ray_index].hit_data.line_of_sight_distance = LOSHit.Distance;
          Rays[ray_index].hit_data.line_of_sight_direction = RadarLocation
              - ReboundHit.ImpactPoint;
          Rays[ray_index].hit_data.line_of_sight_direction.Normalize();
        }      
        // debug only
        if(DebugMode && (debug_counter == 0)){
          //draws the rays cast by sensor (red = no hit, green = hit)
          /*DrawDebugLine(GetWorld(), Rays[ray_index].getReboundStart(),
              hit ? ReboundHit.ImpactPoint : Rays[ray_index].getReboundEnd(MaxRange), 
              hit ? FColor(0,255,0) : FColor(255, 0,0), false, 1, 0, 10.0f);
            if(hit){
              DrawDebugLine(GetWorld(), ReboundHit.ImpactPoint, 
                  ReboundHit.ImpactPoint+ (200.0f * ReboundHit.ImpactNormal),
              FColor(0, 255,255), false, 1, 0, 10 );
            }*/
          }
      });
    }
    GetWorld()->GetPhysicsScene()->GetPxScene()->unlockRead();
    for(int i = rebound_ray_count - 1; i >= 0; i--) { 
      // doing it in reverse to allow element removal easily
      size_t ray_index = reflected_rays[i];
      if(Rays[ray_index].hitted(rebounces)) {
        const float return_intensity = Rays[ray_index].getReturnWayIntensity(
            getTargetMaterial(
              Rays[ray_index].hit_data.hitted_actor_reference,
              Rays[ray_index].hit_data.actor_id,
              Rays[ray_index].hit_data.actor_tag));
        const float return_distance = Rays[ray_index].dynamic_part.distance;
        const float azimuth = Rays[ray_index].static_part.azimuth;
        const float elevation = Rays[ray_index].static_part.elevation;
        const float velocity = Rays[ray_index].dynamic_part.relative_velocity;
        const float sensor_surface = Rays[ray_index].static_part.respective_surface;
        const uint8_t target_tag = Rays[ray_index].hit_data.actor_tag;
        const int target_id = Rays[ray_index].hit_data.actor_id;
        if(DebugMode){
          UE_LOG(LogTemp, Warning, TEXT("registering rebound ray %f %f %f %f %f"),
          azimuth, elevation, velocity, return_intensity, return_distance); 
        }
        if(!ReturnMetrics || (ReturnMetrics && !metrics_only_ray[ray_index]))
          registerDetection(return_intensity, 2.0f * return_distance,
              azimuth, elevation, velocity, sensor_surface,
              target_tag, false, target_id);
        // adding line of sight (los) contribution if los exists
        if(Rays[ray_index].hit_data.line_of_sight_sensor){
          float los_intensity = Rays[ray_index].dynamic_part.accumulated_reflection 
              * Rays[ray_index].static_part.intensity;
          const FVector los_direction = 
              Rays[ray_index].hit_data.line_of_sight_direction;
          const float los_specular_projection = FVector::DotProduct(los_direction, 
              Rays[ray_index].hit_data.reflection_direction);
          // checking if the line of sight ray is inside the illuminated area of
          // the main reflection
          const float lhs_in_reflection = (1.0f - (ray_sin * ray_sin));
          float rhs_in_reflection = (Rays[ray_index].dynamic_part.distance / ray_cos)
              + (los_specular_projection * Rays[ray_index].hit_data.line_of_sight_distance);
          rhs_in_reflection *= rhs_in_reflection * ray_sin * ray_sin 
              / (Rays[ray_index].hit_data.line_of_sight_distance 
                * Rays[ray_index].hit_data.line_of_sight_distance);
          const bool in_reflection_ray = lhs_in_reflection <= rhs_in_reflection;
          los_intensity *= getTargetMaterial(
              Rays[ray_index].hit_data.hitted_actor_reference,
              Rays[ray_index].hit_data.actor_id,
              Rays[ray_index].hit_data.actor_tag)
              ->getNormedReflectionIntensity(
                Rays[ray_index].hit_data.hit_normal, 
                Rays[ray_index].hit_data.hit_incoming_direction,
                Rays[ray_index].hit_data.reflection_direction,
                in_reflection_ray ? Rays[ray_index].hit_data.reflection_direction
                  : los_direction
              );
          const float los_distance = Rays[ray_index].dynamic_part.distance 
              + Rays[ray_index].hit_data.line_of_sight_distance;
          const float los_velocity = velocity + FVector::DotProduct(los_direction, 
              Rays[ray_index].hit_data.actor_velocity);
          const float los_azimuth = getAzimuth(los_direction);
          const float los_elevation = getElevation(los_direction);
          if(!ReturnMetrics || (ReturnMetrics && !metrics_only_ray[ray_index]))
            registerDetection(los_intensity, los_distance, los_azimuth,
                los_elevation, los_velocity, target_tag, false, target_id);
          if(DebugMode) UE_LOG(LogTemp, Warning, 
              TEXT("registering homecoming ray %f %f %f %f %f"), los_azimuth, 
              los_elevation, los_velocity, los_intensity, los_distance);
        }
        Rays[ray_index].updateIntensity(getTargetMaterial(          
            Rays[ray_index].hit_data.hitted_actor_reference,
            Rays[ray_index].hit_data.actor_id,
            Rays[ray_index].hit_data.actor_tag));
        if(DebugMode)  
          UE_LOG(LogTemp, Warning, 
              TEXT("ray angle index %d, hit normal: %s, hit incoming: %s"), 
              ray_index, *(Rays[ray_index].getNormal()).ToString(),
              *(Rays[ray_index].hit_data.hit_incoming_direction).ToString());
      }
      else{ // if ray was not reflected, it is removed from the list of reflected rays
        reflected_rays.erase(reflected_rays.begin() + i);
      }
    }
    if(ReturnMetrics) evaluateRayAccuracyMetric(rebounces);
  }
  // calculate the left intensity in the rays that still not arived at their end
  if(ReturnMetrics) evaluateRayCutoffMetric();

  // finished ray casting
  UE_LOG(LogTemp, Display, TEXT("rays casted, total rays: %d, detection size: %d"), 
      Rays.size(), Data.GetDetectionCount());
  debug_counter = (debug_counter + 1)%debug_tick; // debug only
}

float AHighFidelityRadar::radarEquation(float intensity, float range, float respective_surface){
  float sphere_surface_portion = (RayResolution * RayResolution) / (180.0f * 360.0f);
  float intensity_coefficient = SensorBaseIntensity 
      * (sphere_surface_portion * respective_surface) 
      / ((4.0f * UKismetMathLibrary::GetPI() * range * range * CM2M * CM2M) + 1e-6);
  return intensity * intensity_coefficient;
}
float AHighFidelityRadar::RCSValueEquation(float intensity, float range){
  float reverse_radar_equation = 
    (4.0f * UKismetMathLibrary::GetPI() * range * range * CM2M * CM2M)
    / (SensorBaseIntensity + 1e-6);
  return reverse_radar_equation * intensity;
}
void AHighFidelityRadar::registerDetection(float intensity, float total_distance, float azimuth,
    float elevation, float relative_velocity, uint8_t tag, bool direct_hit, int actor_id){
  // redirects request to the correct function and adds the respective surface
  registerDetection(intensity, total_distance, 
      azimuth, elevation, relative_velocity, 
      sensor_surface_instance->getEffectiveSurface(azimuth, elevation, SensorArea),
      tag, direct_hit, actor_id);
}
void AHighFidelityRadar::registerDetection(float intensity, float total_distance, float azimuth,
      float elevation, float relative_velocity, float respective_surface,
      uint8_t tag, bool direct_hit, int actor_id){
  // transforms the virtual intensity according to choosen equation
  float transformed_intensity = radarEquation(intensity, total_distance * 0.5f,
      respective_surface);
  Cubic.addRayCastingHit(transformed_intensity, relative_velocity, 
      0.5f * total_distance, elevation, azimuth, tag, direct_hit, actor_id,
      ApplyDTFTError);

  if(DebugMode)
    //Debuging: Throw out all detections
    UE_LOG(LogTemp, Warning, TEXT("Registering the detection: %f | intensity: %f"), 
        total_distance, transformed_intensity);
}


const bool AHighFidelityRadar::inCubic(const CubicEntry& entry){
  const bool inSensorFoV = 
      (entry.velocity >= MinVelocity) &&
      (entry.velocity <= MaxVelocity) &&
      (entry.range >= 0.0f) &&
      (entry.range <= MaxRange) &&
      (entry.elevation >= -0.5f * VerticalFOV) &&
      (entry.elevation <= 0.5f * VerticalFOV) &&
      (entry.azimuth >= -0.5f * HorizontalFOV) &&
      (entry.azimuth <= 0.5f * HorizontalFOV);
  return inSensorFoV;
}

int AHighFidelityRadar::ReducedHash(int n, int velocity_index, int range_index,
    int elevation_index, int azimuth_index){
  int hash = (azimuth_index) 
    + ((elevation_index / n) * (Cubic.getHorizontaleSize()));
  hash += ((range_index / n) * (Cubic.getHorizontaleSize())
      * (Cubic.getVerticalSize()));
  hash += ((velocity_index / n) * (Cubic.getRangeSize())
      * (Cubic.getHorizontaleSize()) * (Cubic.getVerticalSize()));
  return hash;
}

//tryout
void AHighFidelityRadar::DoCACFAR(){
  const int n_neighbour = CFAR_N_Neighbour;
  const int n_influence = CFAR_N_Region;
  const int neighbour_count = n_neighbour * n_neighbour * n_neighbour;
  const float influence_norm = 1.0f / (float)(n_influence * n_influence * n_influence);

  if(ThermalNoise){
    // adding noise to all existing entries in the cubic
    for(size_t i = 0; i < Cubic.getCubicSize(); i++){
      Cubic.getCubicEntry(i).intensity +=
          RandomEngine->GetNormalDistribution(ThermalNoiseMean, ThermalNoiseSTD);
      Cubic.getCubicEntry(i).intensity = Cubic.getCubicEntry(i).intensity > 0.0f ? 
          Cubic.getCubicEntry(i).intensity : 0.0f;
    }
  }

  if(RCSInsteadOfIntensity){
    for(size_t i = 0; i < Cubic.getCubicSize(); i++){
      float power = Cubic.getCubicEntry(i).intensity;
      float range = Cubic.getCubicEntry(i).range;
      Cubic.getCubicEntry(i).intensity = RCSValueEquation(power, range);
    }
  }

  std::map<int, std::vector<int>> NeighbourMap;
  std::map<int, std::array<float, 2>> InfluenceMap;
  for(size_t i = 0; i < Cubic.getCubicSize(); i++){
    int velocity_index = Cubic.getVelocityIndex(Cubic.getCubicEntry(i).velocity);
    int range_index = Cubic.getRangeIndex(Cubic.getCubicEntry(i).range);
    int elevation_index = Cubic.getVerticalIndex(Cubic.getCubicEntry(i).elevation);
    int azimuth_index = Cubic.getHorizontalIndex(Cubic.getCubicEntry(i).azimuth);
    const int neighbour_hash = ReducedHash(n_neighbour, velocity_index, 
        range_index, elevation_index, azimuth_index);
    const int influence_hash = ReducedHash(n_influence, velocity_index, 
        range_index, elevation_index, azimuth_index);
    Cubic.getCubicEntry(i).detection_index = influence_hash;
    // if neighbour hash exists: compare intensity to this cell
    if(NeighbourMap.find(neighbour_hash) != NeighbourMap.end()){
      if(Cubic.getCubicEntry(NeighbourMap.at(neighbour_hash)[0]).intensity 
        < Cubic.getCubicEntry(i).intensity){
          NeighbourMap[neighbour_hash].insert(NeighbourMap[neighbour_hash].begin(), i);
      }
      else
        NeighbourMap.at(neighbour_hash).push_back(i);
    }
    else{
      NeighbourMap.emplace(neighbour_hash, std::vector<int>(1, i));
    }
    // if influence hash exists: add to influence
    if(InfluenceMap.find(influence_hash) != InfluenceMap.end()){
      InfluenceMap[influence_hash][0] += Cubic.getCubicEntry(i).intensity;
      InfluenceMap[influence_hash][1] += Cubic.getCubicEntry(i).intensity 
          * Cubic.getCubicEntry(i).intensity;
    }
    else{
      std::array<float, 2> new_influence_entry = {Cubic.getCubicEntry(i).intensity, 
          Cubic.getCubicEntry(i).intensity * Cubic.getCubicEntry(i).intensity};
      InfluenceMap.emplace(influence_hash, new_influence_entry);
    }
  }
  //Calculating the threshold
  for(const auto& region: InfluenceMap){
    int key = region.first;
    InfluenceMap[key].at(1) = influence_norm * (region.second[0] - region.second[1]);
    InfluenceMap[key][0] = region.second[0] + region.second[1]; // 15.8%
  }

  std::vector<rsaux::CubicEntry> suitable_detections = std::vector<rsaux::CubicEntry>();
  suitable_detections.reserve(NeighbourMap.size());
  for(const auto& region: NeighbourMap){
    const int bin_index = region.second[0];
    const int influence_index = Cubic.getCubicEntry(bin_index).detection_index;
    const float influence_intensity = InfluenceMap[influence_index][0];
    const float bin_intensity = Cubic.getCubicEntry(bin_index).intensity;
    if(bin_intensity > influence_intensity){
      float range_deviation =  0.0f;
      float velocity_deviation = 0.0f;
      if(ThermalNoise && ApplyDTFTError){
        float std_noise = RCSInsteadOfIntensity ? 
            RCSValueEquation(ThermalNoiseSTD, Cubic.getCubicEntry(bin_index).range) :
            ThermalNoiseSTD;

        float sigma_spatial = Cubic.BlurFunction->getInverse(1.0f 
            - (std_noise / bin_intensity));
        range_deviation = RandomEngine->GetNormalDistribution(0, sigma_spatial);
        velocity_deviation = RandomEngine->GetNormalDistribution(0, sigma_spatial);
      }
      suitable_detections.push_back({
          Cubic.getCubicEntry(bin_index).velocity + velocity_deviation,
          Cubic.getCubicEntry(bin_index).azimuth,
          Cubic.getCubicEntry(bin_index).elevation,
          Cubic.getCubicEntry(bin_index).range + range_deviation,
          bin_intensity,
          -1, Cubic.getCubicEntry(bin_index).tag, 
          Cubic.getCubicEntry(bin_index).direct_hit, -1});
    }
  }
  if(ThermalNoise){
    float binomial_distribution_probability = 1.0f;
    for(size_t n = 0; n < n_neighbour; n++){
      binomial_distribution_probability *= 1.0 - 0.158;
    }
    binomial_distribution_probability = (1.0f
         - binomial_distribution_probability);
    for (size_t i = 0; i < MaxPointCloudSize; i++){
      float random_r = RandomEngine->GetUniformFloat();
      if(random_r < binomial_distribution_probability){
        float random_az = (RandomEngine->GetUniformFloat() * HorizontalFOV) 
            - (0.5f * HorizontalFOV);
        float random_el = (RandomEngine->GetUniformFloat() * VerticalFOV) 
            - (0.5f * VerticalFOV);
        float random_range = (RandomEngine->GetUniformFloat() * MaxRange);
        float random_vel = 
            (RandomEngine->GetUniformFloat() * (MaxVelocity - MinVelocity)) 
            + MinVelocity;

        suitable_detections.push_back({
          random_vel,
          random_az,
          random_el,
          random_range,
          ThermalNoiseSTD,
          -1, (uint8_t)carla::rpc::CityObjectLabel::None,
          false, -1
        });
      }
    }
  }
  std::sort(suitable_detections.begin(), suitable_detections.end(), 
    [](rsaux::CubicEntry& a, rsaux::CubicEntry& b) {
        return a.intensity > b.intensity;
    });
  for(size_t i = 0; (i < suitable_detections.size()) && (i < MaxPointCloudSize); i++){
    Data.WriteDetection({
        suitable_detections[i].velocity * CM2M * MS2KMH, 
        suitable_detections[i].azimuth,
        suitable_detections[i].elevation,
        suitable_detections[i].range * CM2M,        
        suitable_detections[i].intensity,
        suitable_detections[i].tag,
        suitable_detections[i].direct_hit});
  }
}

void AHighFidelityRadar::sendData(){
  {

    TRACE_CPUPROFILER_EVENT_SCOPE_STR("Send Stream");
    if(SendCubic){
      if(RCSInsteadOfIntensity){
        for(size_t i = 0; i < Cubic.getCubicSize(); i++){
          float power = Cubic.getCubicEntry(i).intensity;
          float range = Cubic.getCubicEntry(i).range;
          Cubic.getCubicEntry(i).intensity = RCSValueEquation(power, range);
        }
      }
      int detection_counter = 0;
      for(size_t i = 0; i < Cubic.getCubicSize(); i++){
        detection_counter++;
        Data.WriteDetection({
            Cubic.getCubicEntry(i).velocity * MS2KMH,
            Cubic.getCubicEntry(i).azimuth,
            Cubic.getCubicEntry(i).elevation,
            Cubic.getCubicEntry(i).range * CM2M,
            Cubic.getCubicEntry(i).intensity,
            Cubic.getCubicEntry(i).tag,
            Cubic.getCubicEntry(i).direct_hit});
        if(detection_counter >= MaxPointCloudSize){
          break;
        }
      }
    }
    else{
      DoCACFAR();
    }
    // check if cubic is to be send or...
    // sending data via stream
    UE_LOG(LogTemp, Warning, TEXT("Sending Stream with detection count: %d"),
        Data.GetDetectionCount());
    auto DataStream = GetDataStream(*this);
    DataStream.SerializeAndSend(*this, Data, DataStream.PopBufferFromPool());
  }
}

void AHighFidelityRadar::calculateAndUpdateRays(){

  // resizing the ray array to the new correct size
  Rays.clear();
  Rays.shrink_to_fit();

  if(ReturnMetrics) metrics_only_ray.clear();
  // filling the ray array accordingly
  UE_LOG(LogTemp, Warning, TEXT("ray resolution: %f, sub count: %f, %f"), 
      RayResolution, HorizontalResolution / RayResolution, 
      VerticalResolution / RayResolution);
  int debug_hash = 0;
  const float lower_antialiasing = -0.5f * AntiAliasingFactor * RayResolution;
  const float upper_antialiasing = 0.5f * AntiAliasingFactor * RayResolution;
  for(float elevation_degree = (-0.5f * VerticalFOV) + (0.5f * RealRayResolution.Y);
      elevation_degree < (0.5f * VerticalFOV);
      elevation_degree += RealRayResolution.Y){
    for(float azimuth_degree = (-0.5f * HorizontalFOV) + (0.5f * RealRayResolution.X); 
        azimuth_degree < (0.5f * HorizontalFOV); 
        azimuth_degree += RealRayResolution.X){
      // doing anti_aliasing
      for(int i = 0; i < RayAntiAliasing; i++){
        const float r1 = RandomEngine->GetUniformFloatInRange(lower_antialiasing, 
            upper_antialiasing);
        const float r2 = RandomEngine->GetUniformFloatInRange(lower_antialiasing, 
            upper_antialiasing);
        // adding little deviation to the angle for anti aliasing
        float azimuth_radian 
            = FMath::DegreesToRadians(azimuth_degree + r1);
        float elevation_radian 
            = FMath::DegreesToRadians(elevation_degree + r2);
        float sin_az, cos_az, sin_elev, cos_elev;
        FMath::SinCos(&sin_az, &cos_az, azimuth_radian);
        FMath::SinCos(&sin_elev, &cos_elev, elevation_radian);
        RadarRayAttachement NewRayData = RadarRayAttachement();

        NewRayData.SetStaticPart(
            FVector(cos_az * cos_elev, sin_az * cos_elev, sin_elev), 
            4.0f * SensorBaseIntensity 
            * gain->getGain(azimuth_degree, elevation_degree, MaxRange),
            azimuth_degree,
            elevation_degree,
            sensor_surface_instance
                ->getEffectiveSurface(
                    azimuth_degree,
                    elevation_degree,
                    SensorArea));
        Rays.push_back(NewRayData);
        if(ReturnMetrics) metrics_only_ray.push_back(false);
        if(DebugMode && (debug_hash < 30))
            UE_LOG(LogTemp, Warning, 
                TEXT("ray added: azimuth: %f, elevation: %f, intensity %f, effective surface %f"),
                azimuth_degree, 
                elevation_degree,
                NewRayData.static_part.intensity,
                NewRayData.static_part.respective_surface);
        debug_hash++;
      }
      if(ReturnMetrics){
        for(int i = 0; i < RayAntiAliasing * MetricsRayUpscalingFactor; i++){
          const float r1 = RandomEngine->GetUniformFloatInRange(
              -0.5f * RayResolution, 
              0.5f * RayResolution);
          const float r2 = RandomEngine->GetUniformFloatInRange(
              -0.5f * RayResolution, 
              0.5f * RayResolution);
          // adding little deviation to the angle for anti aliasing
          float azimuth_radian 
              = FMath::DegreesToRadians(azimuth_degree + r1);
          float elevation_radian 
              = FMath::DegreesToRadians(elevation_degree + r2);
          float sin_az, cos_az, sin_elev, cos_elev;
          FMath::SinCos(&sin_az, &cos_az, azimuth_radian);
          FMath::SinCos(&sin_elev, &cos_elev, elevation_radian);
          RadarRayAttachement NewRayData = RadarRayAttachement();

          NewRayData.SetStaticPart(
              FVector(cos_az * cos_elev, sin_az * cos_elev, sin_elev), 
              4.0f * SensorBaseIntensity 
              * gain->getGain(azimuth_degree, elevation_degree, MaxRange),
              azimuth_degree,
              elevation_degree,
              sensor_surface_instance
                  ->getEffectiveSurface(
                      azimuth_degree,
                      elevation_degree,
                      SensorArea));
          Rays.push_back(NewRayData);
          metrics_only_ray.push_back(true);
        }
      }
    }
  }
  UE_LOG(LogTemp, Warning, 
    TEXT("rays Updated, total data entries: %d, total rays: %d, detection size: %d"),
    Cubic.getCubicSize(), Rays.size(), Data.GetDetectionCount());
}

float AHighFidelityRadar::resolutionCheck(float resolution){ 
  return (resolution > 0.0f ? resolution : 1.0f);
}

int AHighFidelityRadar::rayCountCheck(int ray_count){ 
  return (ray_count > 0 ? ray_count : 1);
}

float AHighFidelityRadar::getElevation(const FVector& incoming_ray){
  const FVector& XVector = GetActorForwardVector();
  const FVector& ZVector = GetActorUpVector();
  FVector normalized_incoming = incoming_ray.GetSafeNormal();
  if(FVector::DotProduct(normalized_incoming, XVector) < 0.0f){
    normalized_incoming = -1.0f * normalized_incoming;
  };
  float cos_elev = FVector::DotProduct(normalized_incoming, ZVector);
  float sign = cos_elev < 0.0f ? -1.0f : 1.0f;
  cos_elev *= sign;
  float elev = FMath::RadiansToDegrees(FMath::Acos(cos_elev));
  return sign * elev;
}

float AHighFidelityRadar::getAzimuth(const FVector& incoming_ray){
  const FVector& XVector = GetActorForwardVector();
  const FVector& YVector = GetActorRightVector();
  FVector normalized_incoming = incoming_ray.GetSafeNormal();
  if(FVector::DotProduct(normalized_incoming, XVector) < 0.0f){
    normalized_incoming = -1.0f * normalized_incoming;
  };
  float cos_az = FVector::DotProduct(normalized_incoming, YVector);
  float sign = cos_az < 0.0f ? -1.0f : 1.0f;
  cos_az *= sign;
  float az = FMath::RadiansToDegrees(FMath::Acos(cos_az));
  return sign * az;
}


void AHighFidelityRadar::evaluateRayAccuracyMetric(int current_rebounce){
  // for each corresponding group:
  for(size_t g = 0; g < Rays.size(); 
      g+= (MetricsRayUpscalingFactor + 1) * RayAntiAliasing){
    int g_start = g;
    int g_end = (MetricsRayUpscalingFactor + 1) * RayAntiAliasing;
    g_end = g_end > Rays.size() ? Rays.size() : g_end;
    FVector average_normal = FVector(0, 0, 0);
    int average_counter = 0;
    int metric_hit_counter = 0;
    for(size_t i = g_start; i < g_end; i++){
      if(!Rays[i].hitted(current_rebounce)) continue; // continue if not hit
      if(!metrics_only_ray[i]){
        average_counter++;
        average_normal += Rays[i].hit_data.hit_normal;
      }
      // we know that first are the non metric and then the metric rays:
      else{
        metric_hit_counter++;
        // Normal Comparison does only make sense if any hits occured
        // for non metric dedicated rays
        if(average_counter){
          TotalNormalComparisons++;
          float projection = FVector::DotProduct(average_normal, 
              Rays[i].hit_data.hit_normal);
          projection = 1 - (projection * projection);
          HitNormalComparison.X += projection;
          HitNormalComparison.Y += projection * projection;
          HitNormalComparison.Z = HitNormalComparison.Z > projection ? 
              projection : HitNormalComparison.Z;
          HitNormalComparison.W = HitNormalComparison.W < projection ?
              projection : HitNormalComparison.W;
        }
      }
    }
    // register hit counts, if any hits took place in this group
    if(metric_hit_counter + average_counter){
      HitCountGroupCounter++;
      average_counter = average_counter == 0 ? 1 : average_counter;
      float ratio = ((float)metric_hit_counter) / ((float)average_counter);
      ratio /= (float)MetricsRayUpscalingFactor;
      HitCountComparison.X += ratio;
      HitCountComparison.Y += ratio * ratio;
      HitCountComparison.Z = HitCountComparison.Z > ratio ? 
          ratio : HitCountComparison.Z;
      HitCountComparison.W = HitCountComparison.W < ratio ?
          ratio : HitCountComparison.W;
    }
  }
}

void AHighFidelityRadar::evaluateRayCutoffMetric(){
  for(size_t i = 0; i < reflected_rays.size(); i++){
    int ray_index = reflected_rays[i];
    if(!metrics_only_ray[ray_index]){
      float intensity_missed = radarEquation(
          Rays[ray_index].dynamic_part.accumulated_reflection
          * Rays[ray_index].static_part.intensity,
          2.0f + Rays[ray_index].dynamic_part.distance,
          Rays[ray_index].static_part.respective_surface);
      AverageIntensityAfterRaycasting.X += intensity_missed;
      AverageIntensityAfterRaycasting.Y += intensity_missed * intensity_missed;
      //tracking the smallest missed intensity
      AverageIntensityAfterRaycasting.Z = 
          AverageIntensityAfterRaycasting.Z > intensity_missed ? 
          intensity_missed : AverageIntensityAfterRaycasting.Z;
      //tracking the highest missed intensity
      AverageIntensityAfterRaycasting.W = 
          AverageIntensityAfterRaycasting.W < intensity_missed ? 
          intensity_missed : AverageIntensityAfterRaycasting.W;
      TotalRaysAfterRaycasting++;
    }      
  }
}

void AHighFidelityRadar::printAndResetMetrics(){
  if(TotalRaysAfterRaycasting){    
    AverageIntensityAfterRaycasting.X /= (float)TotalRaysAfterRaycasting;
    AverageIntensityAfterRaycasting.Y /= (float)TotalRaysAfterRaycasting;
    AverageIntensityAfterRaycasting.Y -= 
      AverageIntensityAfterRaycasting.X * AverageIntensityAfterRaycasting.X;
    UE_LOG(LogTemp, Warning, 
        TEXT("Intensity left after last reflection (the smaller the better): mean %f, sigma %f, min %f, max %f"),
        AverageIntensityAfterRaycasting.X, AverageIntensityAfterRaycasting.Y,
        AverageIntensityAfterRaycasting.Z, AverageIntensityAfterRaycasting.W);
  }
  else{
     UE_LOG(LogTemp, Warning, 
        TEXT("Metrics: no active rays left after last reflection."))
  }
  if(HitCountGroupCounter){
    HitCountComparison.X /= (float)HitCountGroupCounter;
    HitCountComparison.Y /= (float)HitCountGroupCounter;
    HitCountComparison.Y -= 
      HitCountComparison.X * HitCountComparison.X;
    UE_LOG(LogTemp, Warning, 
        TEXT("Surface hit ratio at differnt resolution (<1 means surface overestimated, >1 means surface underestimated): mean %f, sigma %f, min %f, max %f"),
        HitCountComparison.X, HitCountComparison.Y,
        HitCountComparison.Z, HitCountComparison.W);
  }
  else{
     UE_LOG(LogTemp, Warning, 
        TEXT("Metrics: no surface hits took place (something is wrong)."))
  }
  if(TotalNormalComparisons){
    HitNormalComparison.X /= (float)TotalNormalComparisons;
    HitNormalComparison.Y /= (float)TotalNormalComparisons;
    HitNormalComparison.Y -= 
      HitNormalComparison.X * HitNormalComparison.X;
    UE_LOG(LogTemp, Warning, 
        TEXT("Check if hit normal is accurate for ray illumination surface (the smaller the better): mean %f, sigma %f, min %f, max %f"),
        HitNormalComparison.X, HitNormalComparison.Y,
        HitNormalComparison.Z, HitNormalComparison.W);
  }
  else{
     UE_LOG(LogTemp, Warning, 
        TEXT("Metrics: no surface hits took place for normals to be registered (something is wrong)."))
  }
  // reset:
  AverageIntensityAfterRaycasting = FVector4(0, 0, 0, 0);
  TotalRaysAfterRaycasting = 0;
  HitCountComparison = FVector4(0, 0, 0, 0);
  HitCountGroupCounter = 0;
  HitNormalComparison = FVector4(0, 0, 0, 0);
  TotalNormalComparisons = 0;
}

RadarMaterial* AHighFidelityRadar::getMaterialByTag(uint8_t tag){
  bool metallic = 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Fences) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Poles) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Car) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Truck) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Bus) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Train) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Motorcycle) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::TrafficSigns) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::RailTrack) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::GuardRail) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::TrafficLight);
  if(metallic){
        //UE_LOG(LogTemp, Warning, TEXT("metal material")); 
        return metal_material;}
  bool road = 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::RoadLines) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Roads) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Sidewalks) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Ground);
  if(road) return road_material;
  bool building = 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Walls) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Buildings) || 
    (tag == (uint8_t)carla::rpc::CityObjectLabel::Bridge);
  if(building) return building_material;
  return default_material;
}

RadarMaterial* AHighFidelityRadar::getTargetMaterial(AActor* target, int target_id, 
    uint8_t target_tag){
  //checking the custom target lookup
  rsaux::RadarMaterial* custom_material = 
    custom_target_materials.getMaterial(target_id, RadiationFrequency);
  if(custom_material){
    return custom_material;
  }
  /*for(size_t i = 0; i < custom_target_materials.size(); i++){
    if(custom_target_materials[i].target_id == target_id){
      //if material found: reset ticks_since_last_used and return material
      custom_target_materials[i].ticks_since_last_used = 0;
      return custom_target_materials[i].target_material;
    }
  }*/
  return getMaterialByTag(target_tag);
}
