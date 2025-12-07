#include "MechanicalLidar.h"
#include "Kismet/KismetRenderingLibrary.h"
#include "Kismet/KismetMathLibrary.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Components/PrimitiveComponent.h"
#include "Materials/Material.h"
#include "Engine/TextureRenderTarget2D.h"
#include "RenderUtils.h"
#include "Async/ParallelFor.h"
#include "HAL/PlatformTime.h"
#include <fstream>
#include <iostream>

#include <algorithm>

using FLidarData = carla::sensor::data::LidarData;
using FLidarDetection = carla::sensor::data::LidarDetection;

int AMechanicalLidar::GPU_LidarCounter = 0;



void AMechanicalLidar::ignoreParent(USceneCaptureComponent2D* CaptureComponent)
{
    if (!CaptureComponent) return;

    auto HideActor = [CaptureComponent](AActor* Actor)
    {
        if (!Actor) return;
        CaptureComponent->HiddenActors.AddUnique(Actor);

        TInlineComponentArray<UPrimitiveComponent*> PrimitiveComponents(Actor);
        for (UPrimitiveComponent* PrimitiveComponent : PrimitiveComponents)
        {
            CaptureComponent->HiddenComponents.AddUnique(PrimitiveComponent);
        }
        UE_LOG(LogTemp, Log, TEXT("Ignoring parent actor %s in mechanical Lidar."), *Actor->GetName());
    };

    for (AActor* CurrentOwner = CaptureComponent->GetOwner(); CurrentOwner; CurrentOwner = CurrentOwner->GetAttachParentActor())
    {
        if (CurrentOwner->GetName().Contains(TEXT("edgar"), ESearchCase::IgnoreCase))
        {
            HideActor(CurrentOwner);
        }
    }
}


// Sets default values
AMechanicalLidar::AMechanicalLidar(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer){
    // Set this actor to call Tick() every frame. You can turn this off to improve performance if you don't need it.
    PrimaryActorTick.bCanEverTick = true;

    // Initialize render target for capturing the camera view


    this->RenderTargetDepth0 = CreateDefaultSubobject<UTextureRenderTarget2D>(
    FName(*FString::Printf(TEXT("CaptureRenderTargetMechanicalLidar_%d"), GPU_LidarCounter + 0)));
    this->RenderTargetDepth0->CompressionSettings = TextureCompressionSettings::TC_Default;
    this->RenderTargetDepth0->SRGB = false;
    this->RenderTargetDepth0->AddressX = TextureAddress::TA_Clamp;
    this->RenderTargetDepth0->AddressY = TextureAddress::TA_Clamp;

    this->RenderTargetDepth120 = CreateDefaultSubobject<UTextureRenderTarget2D>(
    FName(*FString::Printf(TEXT("CaptureRenderTargetMechanicalLidar_%d"), GPU_LidarCounter + 1)));
    this->RenderTargetDepth120->CompressionSettings = TextureCompressionSettings::TC_Default;
    this->RenderTargetDepth120->SRGB = false;
    this->RenderTargetDepth120->AddressX = TextureAddress::TA_Clamp;
    this->RenderTargetDepth120->AddressY = TextureAddress::TA_Clamp;

    this->RenderTargetDepth240 = CreateDefaultSubobject<UTextureRenderTarget2D>(
    FName(*FString::Printf(TEXT("CaptureRenderTargetMechanicalLidar_%d"), GPU_LidarCounter + 2)));
    this->RenderTargetDepth240->CompressionSettings = TextureCompressionSettings::TC_Default;
    this->RenderTargetDepth240->SRGB = false;
    this->RenderTargetDepth240->AddressX = TextureAddress::TA_Clamp;
    this->RenderTargetDepth240->AddressY = TextureAddress::TA_Clamp;

    // Set the maximum FOV
    this->CaptureComponent0 = CreateDefaultSubobject<USceneCaptureComponent2D>(
    FName(*FString::Printf(TEXT("USceneCaptureComponentCube_MechanicalLidar_%d"), GPU_LidarCounter)));
    check(CaptureComponent0 != nullptr);
    //this->CaptureComponentCube->ViewActor = this;
    this->CaptureComponent0->SetupAttachment(RootComponent);
    this->CaptureComponent0->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives;
    this->CaptureComponent0->bCaptureOnMovement = false;
    this->CaptureComponent0->bCaptureEveryFrame = false;
    this->CaptureComponent0->bAlwaysPersistRenderingState = true;
    this->CaptureComponent0->FOVAngle = 120.0f; // Maximum FOV
    this->CaptureComponent0->CaptureSource = ESceneCaptureSource::SCS_SceneDepth;
    this->CaptureComponent0->TextureTarget = this->RenderTargetDepth0;

    this->CaptureComponent120 = CreateDefaultSubobject<USceneCaptureComponent2D>(
    FName(*FString::Printf(TEXT("USceneCaptureComponentCube_MechanicalLidar_%d"), GPU_LidarCounter + 1)));
    check(CaptureComponent120 != nullptr);
    //this->CaptureComponentCube->ViewActor = this;
    this->CaptureComponent120->SetupAttachment(RootComponent);
    this->CaptureComponent120->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives;
    this->CaptureComponent120->bCaptureOnMovement = false;
    this->CaptureComponent120->bCaptureEveryFrame = false;
    this->CaptureComponent120->FOVAngle = 120.0f; // Maximum FOV
    this->CaptureComponent120->bAlwaysPersistRenderingState = true;
    this->CaptureComponent120->CaptureSource = ESceneCaptureSource::SCS_SceneDepth;
    this->CaptureComponent120->TextureTarget = this->RenderTargetDepth120;
    FRotator DesiredRotation120(0.0f, 240.0f, 0.0f); // Pitch, Yaw, Roll
    this->CaptureComponent120->SetRelativeRotation(DesiredRotation120);

    this->CaptureComponent240 = CreateDefaultSubobject<USceneCaptureComponent2D>(
    FName(*FString::Printf(TEXT("USceneCaptureComponentCube_MechanicalLidar_%d"), GPU_LidarCounter + 2)));
    check(CaptureComponent0 != nullptr);
    //this->CaptureComponentCube->ViewActor = this;
    this->CaptureComponent240->SetupAttachment(RootComponent);
    this->CaptureComponent240->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives;
    this->CaptureComponent240->bCaptureOnMovement = false;
    this->CaptureComponent240->bCaptureEveryFrame = false;
    this->CaptureComponent240->FOVAngle = 120.0f; // Maximum FOV
    this->CaptureComponent240->bAlwaysPersistRenderingState = true;
    this->CaptureComponent240->CaptureSource = ESceneCaptureSource::SCS_SceneDepth;
    this->CaptureComponent240->TextureTarget = this->RenderTargetDepth240;
    FRotator DesiredRotation240(0.0f, 120.0f, 0.0f); // Pitch, Yaw, Roll
    this->CaptureComponent240->SetRelativeRotation(DesiredRotation240);   

    // Initialize materials
    this->DepthMaterial = LoadObject<UMaterial>(nullptr, 
        #if PLATFORM_LINUX
            TEXT("Material'/Carla/PostProcessingMaterials/DepthEffectMaterial_GLSL.DepthEffectMaterial_GLSL'")
        #else
            TEXT("Material'/Carla/PostProcessingMaterials/DepthEffectMaterial.DepthEffectMaterial'")
        #endif
    );
    this->CaptureComponent0->PostProcessSettings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, DepthMaterial));
    this->CaptureComponent120->PostProcessSettings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, DepthMaterial));
    this->CaptureComponent240->PostProcessSettings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, DepthMaterial));


    GPU_LidarCounter += 3;
}


FActorDefinition AMechanicalLidar::GetSensorDefinition(){
  return UActorBlueprintFunctionLibrary::MakeMechanicalLidarDefinition();
}

void AMechanicalLidar::Set(const FActorDescription &ActorDescription)
{
  Super::Set(ActorDescription);
  UActorBlueprintFunctionLibrary::SetMechanicalLidar(ActorDescription, this);
}

void AMechanicalLidar::SetHorizontalFOV(float NewHorizontalFOV){
    UE_LOG(LogTemp, Warning, TEXT("NewHorizontalFOV %f via blueprint."), NewHorizontalFOV);
    if((NewHorizontalFOV > 0.0f) && (NewHorizontalFOV < 160.0f)){
        this->HorizontalFOV = NewHorizontalFOV;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("HorizontalFOV is not in acceptable range."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("HorizontalFOV is set to %f via blueprint."), this->HorizontalFOV );

    InitializeSensor();
}

void AMechanicalLidar::SetVerticalFOV(float NewVerticalFOV){
    UE_LOG(LogTemp, Warning, TEXT("NewVerticalFOV %f via blueprint."), NewVerticalFOV);
    if((NewVerticalFOV > 0 )&& (NewVerticalFOV < 170.0f)){
        this->VerticalFOV = NewVerticalFOV;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("VerticalFOV is not in acceptable range."));
    }
    UE_LOG(LogTemp, Warning, TEXT("VerticalFOV is set to %f via blueprint."), this->VerticalFOV );

    InitializeSensor();
}

void AMechanicalLidar::SetHorizontalResolution(float NewHorizontalResolution){
    UE_LOG(LogTemp, Warning, TEXT("NewHorizontalResolution %f via blueprint."), NewHorizontalResolution);
    if((NewHorizontalResolution > 0.0f) && (NewHorizontalResolution < this->HorizontalFOV)){
        this->HorizontalResolution = NewHorizontalResolution;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("HorizontalResolution is not in acceptable range"));
    }        
    UE_LOG(LogTemp, Warning, TEXT("HorizontalResolution set to %f via blueprint."), this->HorizontalResolution );

    InitializeSensor();
}

void AMechanicalLidar::SetVerticalLayerCount(int NewVerticalLayerCount){
    if(NewVerticalLayerCount > 0){
        this->VerticalLayerCount = NewVerticalLayerCount;
        if(NewVerticalLayerCount <  32){
            UE_LOG(LogTemp, Warning, TEXT("This Sensor was designed to cope with the high fidelity of modern Lidars. Consider using the cpu based RayCasting Lidar instead."));
        }
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("VerticalLayerCount is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("VerticalLayerCount is set to %i via blueprint."), this->VerticalLayerCount);

    InitializeSensor();
}

void AMechanicalLidar::SetRange(float NewRange){
    UE_LOG(LogTemp, Warning, TEXT("NewRange %f via blueprint."), NewRange);
    if(NewRange > 0){
        this->Range = NewRange;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("Range is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("Range is set to %i via blueprint."), this->Range );

    InitializeSensor();
}


void AMechanicalLidar::SetRotationFrequency(float NewFrequency){
    UE_LOG(LogTemp, Warning, TEXT("NewFrequency %f via blueprint."), NewFrequency);
    if(NewFrequency > 0){
        this->RotationFrequency = NewFrequency;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("Range is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("Range is set to %i via blueprint."), this->RotationFrequency );
    InitializeSensor();
}

void AMechanicalLidar::SetOwner(AActor *NewOwner)
{
  Super::SetOwner(NewOwner);
}

// Called when the game starts or when spawned
void AMechanicalLidar::BeginPlay(){
    InitializeSensor();
    Super::BeginPlay();
}

// Called every frame
void AMechanicalLidar::PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaTime) {
    bool expected = false;
    if (!bIsRunning.compare_exchange_strong(expected, true)) {
        UE_LOG(LogTemp, Warning, TEXT("Previous run of PostPhysTick has not finished. Exiting."));
        return;
    }

    double StartTime = FPlatformTime::Seconds();
    int current_call_count = this->CallCount;
    
    int total_points = this->ResolutionX * this->ResolutionY * 3;
    int total_points_per_shader = this->ResolutionX * this->ResolutionY;
    float fraction_start = this->current_delta_time / this->RotationFrequency;
    float fraction_end = (this->current_delta_time + DeltaTime) / this->RotationFrequency;

    
    int start_index = static_cast<int>((float)total_points * fraction_start);
    int end_index = static_cast<int>((float)total_points * fraction_end);
    // check if points in the first shader need to be extracted: if either current start time is in the first third or overshoots 1, then it is this one
    int start_index_0 = start_index < total_points_per_shader ? start_index : -1;
    start_index_0 = end_index > total_points_per_shader ? 0 : start_index_0;
    int end_index_0 = start_index < total_points_per_shader ? total_points_per_shader - 1: start_index_0;
    end_index_0 = end_index > total_points_per_shader ? 
        (end_index > 2 * total_points_per_shader ? total_points_per_shader - 1 : (end_index - total_points_per_shader)) : start_index_0;
    
    int start_index_120 = start_index < 2* total_points_per_shader ?
        (start_index >= total_points_per_shader ? start_index : total_points_per_shader): -1;
    int end_index_120 = end_index > 2* total_points_per_shader ? 2* total_points_per_shader - 1 : end_index;

    int start_index_240 = start_index < total_points ?
        (start_index >= 2 * total_points_per_shader ? start_index : 2 * total_points_per_shader): -1;
    int end_index_240 = end_index > total_points ? total_points - 1 : end_index;

    CaptureDepthBuffer(this->CaptureComponent0, this->RenderTargetDepth0, this->DepthPixels_0, 0, start_index_0, end_index_0);
    CaptureDepthBuffer(this->CaptureComponent120, this->RenderTargetDepth120, this->DepthPixels_120, offset120, start_index_120, end_index_120);
    CaptureDepthBuffer(this->CaptureComponent240, this->RenderTargetDepth240, this->DepthPixels_240, offset240, start_index_240, end_index_240);
    ExtractPointCloud();
    this->CallCount++;

    // Increment the call count

    double EndTime = FPlatformTime::Seconds();
    double Duration = EndTime - StartTime;
    UE_LOG(LogTemp, Log, TEXT("PostPhysTick execution time: %f seconds"), Duration);

    bIsRunning.store(false);
}

void AMechanicalLidar::InitializeSensor() {

    if(VerticalFOV > 120.0 || VerticalFOV < 0.0){
        UE_LOG(LogTemp, Warning, TEXT("Bad Vertical FOV parameter:%f"), VerticalFOV);
        return;
    }
    // Additional initialization if needed
    this->PointsPerLayer = this->HorizontalFOV / this->HorizontalResolution;
    auto resolution = calculateTextureResolution();
    this->ResolutionX = resolution.first;
    this->ResolutionY = resolution.second;
    this->RenderTargetDepth0->InitAutoFormat(this->ResolutionX, this->ResolutionY);
    this->RenderTargetDepth120->InitAutoFormat(this->ResolutionX, this->ResolutionY);
    this->RenderTargetDepth240->InitAutoFormat(this->ResolutionX, this->ResolutionY);
    this->CaptureComponent0->FOVAngle = 120;
    this->CaptureComponent120->FOVAngle = 120;
    this->CaptureComponent240->FOVAngle = 120;

    ignoreParent(CaptureComponent0);
    ignoreParent(CaptureComponent120);
    ignoreParent(CaptureComponent240);

    UE_LOG(LogTemp, Warning, TEXT("Video resolution is now %i x %i"), this->ResolutionX, this->ResolutionY);

    // initialize arrays with correct length
    const int32 PixelCount = this->ResolutionX * this->ResolutionY;
    this->DepthPixels_0.SetNumUninitialized(PixelCount);
    this->DepthPixels_120.SetNumUninitialized(PixelCount);
    this->DepthPixels_240.SetNumUninitialized(PixelCount);

    this->CurrentDepthValues.SetNumUninitialized(PixelCount * 3);
    this->offset120 = PixelCount;
    this->offset240 = PixelCount * 2;
    //detection relevant elements
    this->ScanPattern = std::vector<ScanPatternElement>();
    getScanPattern();
    //initializing the necessary points per channel array for the lidar data
    this->points_per_channel = std::vector<uint32_t>(this->VerticalLayerCount, this->PointsPerLayer);
    current_delta_time = 0.0f;
}

void AMechanicalLidar::CaptureDepthBuffer(
    USceneCaptureComponent2D* component,
    UTextureRenderTarget2D* target,
    TArray<FFloat16Color>& DepthBuffer,
    int offset,
    int start_index,
    int end_index)
{
    // Ensure CaptureComponentCube and RenderTargetDepth are valid
    if (!component || !target)
    {
        UE_LOG(LogTemp, Warning, TEXT("CaptureComponentCube or RenderTargetDepth is not initialized."));
        return;
    }

    // Trigger a capture
    component->CaptureScene();


    // Ensure the render target resource is ready
    if (target->Resource == nullptr)
    {
        UE_LOG(LogTemp, Warning, TEXT("RenderTargetDepth resource is not ready."));
        return;
    }

    // Get the texture render target resource
    FTextureRenderTargetResource* RenderTargetResource = target->GameThread_GetRenderTargetResource();
    if (!RenderTargetResource)
    {
        UE_LOG(LogTemp, Warning, TEXT("Failed to get render target resource."));
        return;
    }

    if (!RenderTargetResource->ReadFloat16Pixels(DepthBuffer))
    {
        UE_LOG(LogTemp, Error, TEXT("Failed to read float16 pixels from RenderTarget"));
        return;
    }

    const int32 PixelCount = DepthBuffer.Num();
    ParallelFor(PixelCount, [&, offset](int32 Index){
        const float DepthCentimeters = DepthBuffer[Index].R.GetFloat();
        this->CurrentDepthValues[Index + offset] = DepthCentimeters / 100.0f;
    });
}

void AMechanicalLidar::ExtractPointCloud(){
    // adapt to new approach where the pattern list is used as a reference!
    this->Data.ResetMemory(this->points_per_channel);

    ParallelFor(this->ScanPattern.size(), [&](int Index){
        int idx = this->ScanPattern[Index].image_index;
        if(idx >= 0){ // only if valid scan
            float current_depth = this->CurrentDepthValues[idx];
            float detection_depth_square = current_depth * current_depth;
            
            float detection_depth = (this->ScanPattern[Index].x * this->ScanPattern[Index].x) 
                    + (this->ScanPattern[Index].y * this->ScanPattern[Index].y) 
                    + (this->ScanPattern[Index].z * this->ScanPattern[Index].z);
            detection_depth *=  detection_depth_square;
            FLidarDetection new_detection = FLidarDetection(
                        this->ScanPattern[Index].z * current_depth,
                        this->ScanPattern[Index].x * current_depth,
                        this->ScanPattern[Index].y * current_depth,
                        1.0 / (detection_depth * detection_depth),
                        this->ScanPattern[Index].azimuth,
                        this->ScanPattern[Index].elevation,
                        sqrt(detection_depth)
            );
            if(detection_depth < (this->Range * this->Range)){ // check if in range        
                {
                    FScopeLock Lock(&CriticalSolidStateLidarSection); // Thread Safety
                    this->Data.WritePointSync(new_detection); // write point to data
                }
            }
        } 
    });
    auto DataStream = GetDataStream(*this);
    DataStream.SerializeAndSend(*this, Data, DataStream.PopBufferFromPool());
}

void AMechanicalLidar::getScanPattern(){
    // initialize the pattern vector
    this->ScanPattern = std::vector<ScanPatternElement>();
    float VerticalResolution = this->VerticalFOV / (float)VerticalLayerCount;
    UE_LOG(LogTemp, Warning, TEXT("VerticalResolution: %f"), VerticalResolution);
            
    for(float azimuth_step = (-0.5 * HorizontalFOV) + (0.5 * HorizontalResolution); azimuth_step <= 0.5 *HorizontalFOV; azimuth_step += HorizontalResolution){
        for(float vertical_step = (-0.5 * VerticalFOV) + (0.5 * VerticalResolution); vertical_step <= 0.5 * VerticalFOV; vertical_step += VerticalResolution){
            int orientation_index = (azimuth_step < -60.0f ? 2 : (azimuth_step > 60.0f ? 1 : 0));
            float azimuth_capture_component = (azimuth_step < -60.0f ? azimuth_step + 120.0f : (azimuth_step > 60.0f ? azimuth_step - 120.0f : azimuth_step));
            FVector ray_orientation = getWorldPosition(azimuth_step, vertical_step);
            FVector ray_orientation_capture_component = getWorldPosition(azimuth_capture_component, vertical_step);
            float normalizing_z = ray_orientation_capture_component.Z;
            normalizing_z = normalizing_z < 0.0 ? -1.0f * normalizing_z : normalizing_z;
            if(normalizing_z > 1e-6){
                ray_orientation /= normalizing_z;
                ray_orientation_capture_component /= normalizing_z;
            }

            auto pixel_coords = World2Pixel(ray_orientation_capture_component.X, ray_orientation_capture_component.Y, ray_orientation_capture_component.Z);
            int pixel_index = PixelCoords2Index(pixel_coords.first, pixel_coords.second);
            if(pixel_index < 0 || pixel_index >= (this->ResolutionX * this->ResolutionY)){
                UE_LOG(LogTemp, Warning, TEXT("Unvalid Pixel detected: %i  for az %f (corrected: %f) and lat %f"), pixel_index, azimuth_step, azimuth_capture_component, vertical_step);
            }
            if(orientation_index == 1)
                pixel_index += offset120;
            else if(orientation_index == 2)
                pixel_index += offset240;
            ScanPatternElement new_element = {pixel_index, 
                ray_orientation.X,
                ray_orientation.Y,
                ray_orientation.Z,
                static_cast<float>(azimuth_step),
                static_cast<float>(vertical_step)};
            this->ScanPattern.push_back(new_element);
        }
    }
}

FVector AMechanicalLidar::getWorldPosition(float azimuth, float altitude){
    // Convert azimuth and altitude from degrees to radians
    float azimuthRad = FMath::DegreesToRadians(azimuth);
    float altitudeRad = FMath::DegreesToRadians(altitude);
    
    // Convert spherical coordinates (azimuth, altitude) to Cartesian coordinates (x, y, z)
    float x = FMath::Cos(altitudeRad) * FMath::Sin(azimuthRad);
    float y = FMath::Sin(altitudeRad);
    float z = FMath::Cos(altitudeRad) * FMath::Cos(azimuthRad);
    
    // Normalize the direction vector
    FVector world_pos = FVector(x, y, z);
    return world_pos;
}

std::pair<int, int> AMechanicalLidar::World2Pixel(float x, float y, float depth){
    float aspect_ratio = (float)this->ResolutionY / (float)this->ResolutionX;
    float fov_rad = UKismetMathLibrary::DegreesToRadians(120.0f);
    float vfov_rad = 2.0 * UKismetMathLibrary::Atan(UKismetMathLibrary::Tan(fov_rad * 0.5) * aspect_ratio);
    
    float u = (-1.0 * x / (2.0 * depth * UKismetMathLibrary::Tan(fov_rad * 0.5))) + 0.5;
    float v = (-1.0 * y / (2.0 * depth * UKismetMathLibrary::Tan(vfov_rad * 0.5))) + 0.5;
    
    int pixelx = (u * (float)this->ResolutionX) - 0.5;
    int pixely = (v * (float)this->ResolutionY) - 0.5;

    if(pixely > this->ResolutionY || pixelx > this->ResolutionX || pixely < 0 || pixelx < 0){
        UE_LOG(LogTemp, Warning, TEXT("pixels outside resolution: %i %i for  u, v: %f %f"), pixelx, pixely, u, v);
    }
    
    return {pixelx, pixely};
}

int AMechanicalLidar::PixelCoords2Index(int pixelx, int pixely){
    return (pixely * this->ResolutionX) + pixelx;
}

std::pair<int, int> AMechanicalLidar::calculateTextureResolution(){
    float fov_120 = UKismetMathLibrary::DegreesToRadians(120);
    float vfov_rad = UKismetMathLibrary::DegreesToRadians(this->VerticalFOV);
    float VerticalResolution = VerticalFOV / (float)VerticalLayerCount;
    
    float u_step_size = UKismetMathLibrary::Tan(UKismetMathLibrary::DegreesToRadians(this->HorizontalResolution));
    float v_step_size = UKismetMathLibrary::Tan(UKismetMathLibrary::DegreesToRadians(VerticalResolution));
    float min_step_size = u_step_size > v_step_size ? v_step_size : u_step_size;
    UE_LOG(LogTemp, Warning, TEXT("step size %f %f"), u_step_size, v_step_size);

    FVector edge_vector = getWorldPosition(60.0f, this->VerticalFOV/2.0f);
    edge_vector /= edge_vector.Z;

    float u = UKismetMathLibrary::Tan(fov_120 / 2.0);
    float v = edge_vector.Y;
    UE_LOG(LogTemp, Warning, TEXT("u v %f %f"), u, v);
    int resolution_x = int((u / min_step_size) * 1.1);
    int resolution_y = int((edge_vector.Y / min_step_size) * 1.1) + 100;

    // Unreal supports max resolutions of 8192, but to ensure real time behaviour here resolution is limited to 2K
    if(resolution_x > this->max_resolution){
        UE_LOG(LogTemp, Warning, TEXT("Horizontal Resolution %i is to high! , reduced to %i"), resolution_x, this->max_resolution);
        resolution_x = this->max_resolution;
    }
    if(resolution_y > this->max_resolution){
        UE_LOG(LogTemp, Warning, TEXT("Vertical Resolution %i is to high! , reduced to %fi"), resolution_y, this->max_resolution);
        resolution_y = this->max_resolution;
    }
    UE_LOG(LogTemp, Warning, TEXT("Vertical Resolution %i and horizontal resolution %i"), resolution_x, resolution_y);

    return {resolution_x, resolution_y};
}
