#include "SolidStateLidar.h"
#include "Kismet/KismetRenderingLibrary.h"
#include "Kismet/KismetMathLibrary.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"
#include "Components/PrimitiveComponent.h"
#include "Materials/Material.h"
#include "Engine/TextureRenderTarget2D.h"
#include "RenderUtils.h"
#include "Async/ParallelFor.h"
#include "HAL/PlatformTime.h"
#include "EngineUtils.h"
#include <fstream>
#include <iostream>
#include <cmath>

#include <algorithm>

using FLidarData = carla::sensor::data::LidarData;
using FLidarDetection = carla::sensor::data::LidarDetection;

int ASolidStateLidar::GPU_LidarCounter = 0;

static void ignoreParent(USceneCaptureComponent2D* CaptureComponent)
{
    if (!CaptureComponent) return;

    auto HideActor = [CaptureComponent](AActor* A)
    {
        if (!A) return;
        CaptureComponent->HiddenActors.AddUnique(A);

        TInlineComponentArray<UPrimitiveComponent*> PrimComps(A);
        for (UPrimitiveComponent* PC : PrimComps)
        {
            CaptureComponent->HiddenComponents.AddUnique(PC);
        }
        UE_LOG(LogTemp, Log, TEXT("Ignoring parent actor %s in mechanical Lidar."), *A->GetName());
    };

    // climb owner → parent → grandparent
    for (AActor* Cur = CaptureComponent->GetOwner(); Cur; Cur = Cur->GetAttachParentActor())
    {
        if (Cur->GetName().Contains(TEXT("edgar"), ESearchCase::IgnoreCase))
        {
            HideActor(Cur);
        }
    }
}

void SaveRGBValuesToFile(const TArray<FColor>& RGBValues, const std::string& filename)
{
    std::ofstream outFile(filename);

    if (outFile.is_open())
    {
        for (const FColor& color : RGBValues)
        {
            outFile << static_cast<int>(color.R) << " "
                    << static_cast<int>(color.G) << " "
                    << static_cast<int>(color.B) << "\n";
        }
        outFile.close();
    }
    else
    {
         UE_LOG(LogTemp, Error, TEXT("Unable to open file"));
    }
}

// Sets default values
ASolidStateLidar::ASolidStateLidar(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer){
    // Set this actor to call Tick() every frame. You can turn this off to improve performance if you don't need it.
    PrimaryActorTick.bCanEverTick = true;

    // Initialize render target for capturing the camera view
    this->RenderTargetDepth = CreateDefaultSubobject<UTextureRenderTarget2D>(
    FName(*FString::Printf(TEXT("CaptureRenderTargetGPULidar_d%d"), GPU_LidarCounter)));
    this->RenderTargetDepth->CompressionSettings = TextureCompressionSettings::TC_Default;
    this->RenderTargetDepth->SRGB = false;
    this->RenderTargetDepth->bAutoGenerateMips = false;
    this->RenderTargetDepth->bGPUSharedFlag = true;
    this->RenderTargetDepth->AddressX = TextureAddress::TA_Clamp;
    this->RenderTargetDepth->AddressY = TextureAddress::TA_Clamp;
    UE_LOG(LogTemp, Warning, TEXT("RenderTargetDepth init."));

    // Set the maximum FOV
    this->CaptureComponent2D = CreateDefaultSubobject<USceneCaptureComponent2D>(
    FName(*FString::Printf(TEXT("USceneCaptureComponent2D_GPULidar_%d"), GPU_LidarCounter)));
    check(CaptureComponent2D != nullptr);
    //this->CaptureComponent2D->ViewActor = this;
    this->CaptureComponent2D->SetupAttachment(RootComponent);
    this->CaptureComponent2D->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives;
    this->CaptureComponent2D->bCaptureOnMovement = false;
    this->CaptureComponent2D->bCaptureEveryFrame = false;
    this->CaptureComponent2D->bAlwaysPersistRenderingState = true;
    this->CaptureComponent2D->FOVAngle = 170.0f; // Maximum FOV
    this->CaptureComponent2D->CaptureSource = ESceneCaptureSource::SCS_SceneDepth;
    //this->CaptureComponent2D->CaptureSource = ESceneCaptureSource::SCS_FinalColorHDR;
    this->CaptureComponent2D->TextureTarget = this->RenderTargetDepth;
    // Ignore parent actor during rendering and set clip plane to 100.0f
    this->CaptureComponent2D->HiddenActors.Add(this);
    //this->CaptureComponent2D->HiddenActors.Add(GetOwner());
    //this->CaptureComponent2D->HiddenComponents.Add(Cast<UPrimitiveComponent>(GetOwner()->GetRootComponent()));
    UE_LOG(LogTemp, Warning, TEXT("CaptureComponent2D init."));

    this->RenderTargetNormals = CreateDefaultSubobject<UTextureRenderTarget2D>(
    FName(*FString::Printf(TEXT("CaptureRenderTargetGPULidar_Normals_%d"), GPU_LidarCounter)));
    this->RenderTargetNormals->CompressionSettings = TextureCompressionSettings::TC_Default;
    this->RenderTargetNormals->SRGB = false;
    this->RenderTargetNormals->bAutoGenerateMips = false;
    this->RenderTargetNormals->bGPUSharedFlag = true;
    this->RenderTargetNormals->AddressX = TextureAddress::TA_Clamp;
    this->RenderTargetNormals->AddressY = TextureAddress::TA_Clamp;
    // Optionally, set the resolution if known:
    // this->RenderTargetNormals->InitAutoFormat(this->ResolutionX, this->ResolutionY);
    UE_LOG(LogTemp, Warning, TEXT("RenderTargetNormals init."));

    this->CaptureComponent2D_Normals = CreateDefaultSubobject<USceneCaptureComponent2D>(
        FName(*FString::Printf(TEXT("USceneCaptureComponent2D_GPULidar_Normals_%d"), GPU_LidarCounter)));
    this->CaptureComponent2D_Normals->SetupAttachment(RootComponent);
    this->CaptureComponent2D_Normals->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives;
    this->CaptureComponent2D_Normals->bCaptureOnMovement = false;
    this->CaptureComponent2D_Normals->bCaptureEveryFrame = false;
    this->CaptureComponent2D_Normals->bAlwaysPersistRenderingState = true;
    this->CaptureComponent2D_Normals->FOVAngle = 170.0f;
    // Use final color HDR with a post-process material that outputs normals.
    this->CaptureComponent2D_Normals->CaptureSource = ESceneCaptureSource::SCS_FinalColorHDR;
    this->CaptureComponent2D_Normals->TextureTarget = this->RenderTargetNormals;

    // Load your normals material (ensure the path is correct)
    this->NormalMaterial = LoadObject<UMaterial>(nullptr, TEXT("Material'/Carla/PostProcessingMaterials/NormalsEffectMaterial.NormalsEffectMaterial'"));
    this->CaptureComponent2D_Normals->PostProcessSettings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, NormalMaterial));
    UE_LOG(LogTemp, Warning, TEXT("CaptureComponent2D_Normals init."));


   
    //SceneCaptureSensor_local_ns::SetCameraDefaultOverrides(*CaptureComponent2D);

    // Initialize materials
    this->DepthMaterial = LoadObject<UMaterial>(nullptr, 
        #if PLATFORM_LINUX
            TEXT("Material'/Carla/PostProcessingMaterials/DepthEffectMaterial_GLSL.DepthEffectMaterial_GLSL'")
        #else
            TEXT("Material'/Carla/PostProcessingMaterials/DepthEffectMaterial.DepthEffectMaterial'")
        #endif
    );
    this->CaptureComponent2D->PostProcessSettings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, DepthMaterial));
    GPU_LidarCounter++;
}


FActorDefinition ASolidStateLidar::GetSensorDefinition(){
  return UActorBlueprintFunctionLibrary::MakeSolidStateLidarDefinition();
}

void ASolidStateLidar::Set(const FActorDescription &ActorDescription)
{
  Super::Set(ActorDescription);
  UActorBlueprintFunctionLibrary::SetSolidStateLidar(ActorDescription, this);
}

void ASolidStateLidar::SetHorizontalFOV(float NewHorizontalFOV){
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

void ASolidStateLidar::SetVerticalFOV(float NewVerticalFOV){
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

void ASolidStateLidar::SetHorizontalResolution(float NewHorizontalResolution){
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

void ASolidStateLidar::SetVerticalLayerCount(int NewVerticalLayerCount){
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

void ASolidStateLidar::SetRange(float NewRange){
    UE_LOG(LogTemp, Warning, TEXT("NewRange %f via blueprint."), NewRange);
    if(NewRange > 0){
        this->Range = NewRange;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("Range is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("Range is set to %i via blueprint."), this->Range);
}

void ASolidStateLidar::SetXStandardDeviation(float NewXStandardDeviation){
    UE_LOG(LogTemp, Warning, TEXT("NewXStandardDeviation %f via blueprint."), NewXStandardDeviation);
    if(NewXStandardDeviation > 0){
        this->XStandardDeviation = NewXStandardDeviation;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("XStandardDeviation is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("XStandardDeviation is set to %i via blueprint."), this->XStandardDeviation);
}

void ASolidStateLidar::SetYStandardDeviation(float NewYStandardDeviation){
    UE_LOG(LogTemp, Warning, TEXT("NewYStandardDeviation %f via blueprint."), NewYStandardDeviation);
    if(NewYStandardDeviation > 0){
        this->YStandardDeviation = NewYStandardDeviation;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("YStandardDeviation is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("YStandardDeviation is set to %f via blueprint."), this->YStandardDeviation);
}

void ASolidStateLidar::SetZStandardDeviation(float NewZStandardDeviation){
    UE_LOG(LogTemp, Warning, TEXT("NewZStandardDeviation %f via blueprint."), NewZStandardDeviation);
    if(NewZStandardDeviation > 0){
        this->ZStandardDeviation = NewZStandardDeviation;
    }
    else{
        UE_LOG(LogTemp, Warning, TEXT("ZStandardDeviation is negative, must be positive."));
    }        
    UE_LOG(LogTemp, Warning, TEXT("ZStandardDeviation is set to %f via blueprint."), this->ZStandardDeviation);
}

void ASolidStateLidar::SetScanPatternFolder(FString NewScanPatternPath){
    this->ScanPatternPath = NewScanPatternPath;
    InitializeSensor();
}

void ASolidStateLidar::SetScanPatternOutput(FString NewScanPatternOutput){
    this->ScanPatternOutput = NewScanPatternOutput;
}

// Called when the game starts or when spawned
void ASolidStateLidar::BeginPlay(){
    std::string outputPath = TCHAR_TO_UTF8(*this->ScanPatternOutput);
    InitializeSensor();
    saveScanPattern(outputPath);
    Super::BeginPlay();
}

// Called every frame
void ASolidStateLidar::PostPhysTick(UWorld* World, ELevelTick TickType, float DeltaTime) {
    bool expected = false;
    if (!bIsRunning.compare_exchange_strong(expected, true)) {
        UE_LOG(LogTemp, Warning, TEXT("[LIDAR] PostPhysTick: previous run not finished, skipping."));
        return;
    }

    static uint64 TickId = 0; ++TickId;
    const double tStart = FPlatformTime::Seconds();
    UE_LOG(LogTemp, Verbose, TEXT("[LIDAR] Tick #%llu start  Δt=%.4f  RT=%dx%d"),
        TickId, DeltaTime, ResolutionX, ResolutionY);

    if (!CaptureComponent2D || !RenderTargetDepth)
        UE_LOG(LogTemp, Error, TEXT("[LIDAR] Depth capture not ready (Comp=%p, RT=%p)"), CaptureComponent2D, RenderTargetDepth);
    if (!CaptureComponent2D_Normals || !RenderTargetNormals)
        UE_LOG(LogTemp, Error, TEXT("[LIDAR] Normal capture not ready (Comp=%p, RT=%p)"), CaptureComponent2D_Normals, RenderTargetNormals);

    if (CaptureComponent2D)         CaptureComponent2D->CaptureScene();
    if (CaptureComponent2D_Normals) CaptureComponent2D_Normals->CaptureScene();

    const double t0 = FPlatformTime::Seconds();
    CaptureDepthBuffer();
    const double t1 = FPlatformTime::Seconds();
    UE_LOG(LogTemp, Verbose, TEXT("[LIDAR] Depth read %.3f ms (vals=%d)"),
        (t1 - t0) * 1000.0, CurrentDepthValues.Num());

    CaptureNormalBuffer();
    const double t2 = FPlatformTime::Seconds();
    UE_LOG(LogTemp, Verbose, TEXT("[LIDAR] Normals read %.3f ms (vals=%d)"),
        (t2 - t1) * 1000.0, CurrentNormalVectors.Num());

    ExtractPointCloud();
    const double t3 = FPlatformTime::Seconds();
    UE_LOG(LogTemp, Verbose, TEXT("[LIDAR] ExtractPointCloud %.3f ms (detections=%d)"),
        (t3 - t2) * 1000.0, (int32)detection_array.size());

    AddGaussianNoise();
    const double t4 = FPlatformTime::Seconds();
    SendData();
    const double t5 = FPlatformTime::Seconds();

    UE_LOG(LogTemp, Log, TEXT("[LIDAR] Noise %.3f ms | Send %.3f ms | TOTAL %.3f ms (Tick #%llu)"),
        (t4 - t3) * 1000.0, (t5 - t4) * 1000.0, (t5 - tStart) * 1000.0, TickId);

    bIsRunning.store(false);
}


void ASolidStateLidar::InitializeSensor() {
    UE_LOG(LogTemp, Warning, TEXT("[LIDAR] InitializeSensor: start  H=%.2f  V=%.2f  HRes=%.3f  Layers=%d  Range=%.2f"),
        HorizontalFOV, VerticalFOV, HorizontalResolution, VerticalLayerCount, Range);

    if (VerticalFOV > 170.f || HorizontalFOV > 170.f || VerticalFOV <= 0.f || HorizontalFOV <= 0.f) {
        UE_LOG(LogTemp, Error, TEXT("[LIDAR] Bad FOV parameters: H=%.2f V=%.2f"), HorizontalFOV, VerticalFOV);
        return;
    }

    PointsPerLayer = HorizontalFOV / HorizontalResolution;

    const auto res = calculateTextureResolution();
    ResolutionX = res.first;
    ResolutionY = res.second;
    UE_LOG(LogTemp, Warning, TEXT("[LIDAR] Requested RT size: %d x %d"), ResolutionX, ResolutionY);

    if (ResolutionX <= 0 || ResolutionY <= 0 || !FMath::IsFinite((float)ResolutionX) || !FMath::IsFinite((float)ResolutionY)) {
        UE_LOG(LogTemp, Error, TEXT("[LIDAR] Invalid RT size => aborting init."));
        return;
    }

    // Configure RTs
    // RenderTargetDepth->RenderTargetFormat   = RTF_RGBA16f;
    // RenderTargetDepth->SRGB                 = false;
    RenderTargetDepth->InitAutoFormat(ResolutionX, ResolutionY);
    UE_LOG(LogTemp, Log, TEXT("[LIDAR] Depth RT initialized: %d x %d"), RenderTargetDepth->SizeX, RenderTargetDepth->SizeY);

    // RenderTargetNormals->RenderTargetFormat = RTF_RGBA8;
    // RenderTargetNormals->SRGB               = false;
    RenderTargetNormals->InitAutoFormat(ResolutionX, ResolutionY);
    UE_LOG(LogTemp, Log, TEXT("[LIDAR] Normal RT initialized: %d x %d"), RenderTargetNormals->SizeX, RenderTargetNormals->SizeY);

    CaptureComponent2D->FOVAngle         = HorizontalFOV;
    CaptureComponent2D_Normals->FOVAngle = HorizontalFOV;

    ignoreParent(CaptureComponent2D);

    // Buffers
    const int64 pixelCount = (int64)ResolutionX * (int64)ResolutionY;
    DepthPixels.SetNumUninitialized(pixelCount);
    NormalPixels.SetNumUninitialized(pixelCount);
    CurrentDepthValues.SetNumUninitialized(pixelCount);
    CurrentNormalVectors.SetNumUninitialized(pixelCount);
    UE_LOG(LogTemp, Error, TEXT("[LIDAR] Buffers allocated: %lld pixels"), pixelCount);

    // Scan pattern
    const bool hasCSV = !ScanPatternPath.IsEmpty() && FPaths::FileExists(ScanPatternPath);
    UE_LOG(LogTemp, Error, TEXT("[LIDAR] ScanPatternPath=\"%s\" (exists=%s)"),
        *ScanPatternPath, hasCSV ? TEXT("true") : TEXT("false"));

    ScanPattern.clear();
    if (hasCSV) {
        std::string inputPath = TCHAR_TO_UTF8(*ScanPatternPath);
        getScanPatternFromCSV(inputPath);
        UE_LOG(LogTemp, Error, TEXT("[LIDAR] Loaded ScanPattern from CSV. size=%d"), (int32)ScanPattern.size());
    } else {
        getScanPattern();
        UE_LOG(LogTemp, Error, TEXT("[LIDAR] Generated ScanPattern procedurally. size=%d"), (int32)ScanPattern.size());
    }
    // getScanPatternFromCSV("/home/ubuntu/Nils/ScanPatternFolder/ScanPatternInput.csv");

    points_per_channel = std::vector<uint32_t>(VerticalLayerCount, PointsPerLayer);
    UE_LOG(LogTemp, Log, TEXT("[LIDAR] points_per_channel: layers=%d  points/layer=%u"),
        VerticalLayerCount, PointsPerLayer);

    UE_LOG(LogTemp, Warning, TEXT("[LIDAR] InitializeSensor: done."));
}


void ASolidStateLidar::CaptureDepthBuffer() {
    if (!CaptureComponent2D || !RenderTargetDepth) return;
    // CaptureComponent2D->CaptureScene();
    FTextureRenderTargetResource* RT = RenderTargetDepth->GameThread_GetRenderTargetResource();
    if (!RT) return;
    FReadSurfaceDataFlags Flags(RCM_UNorm);
    Flags.SetLinearToGamma(false);
    // Sync read (simple path; consider FRHIGPUTextureReadback for async)
    if (!RT->ReadFloat16Pixels(DepthPixels)) return;
    const int32 Num = DepthPixels.Num();
    ParallelFor(Num, [this](int32 i){
        const float d = DepthPixels[i].R.GetFloat();
        CurrentDepthValues[i] = d / 100.0f; // cm -> m
    });
}


void ASolidStateLidar::ExtractPointCloud(){
    // adapt to new approach where the pattern list is used as a reference!
    detection_array.clear();
    const int32 PatternSize = this->ScanPattern.size();
    UE_LOG(LogTemp, Warning, TEXT("ExtractPointCloud: Scan Pattern size %i"), PatternSize);

    TArray<FLidarDetection> ThreadDetections;
    ThreadDetections.SetNum(PatternSize);
    TArray<uint8> ValidDetectionFlags;
    ValidDetectionFlags.Init(0, PatternSize);

    ParallelFor(PatternSize, [&](int Index){
        const ScanPatternElement& Element = this->ScanPattern[Index];

        float interpolated_depth = 0.0f;
        float index_0_depth = CurrentDepthValues[Element.neighbor_indices[0]];
        float weight_sum = 0.0f;
        float depth_delta = 0.0f;
        int normal_idx = -1;
        float max_weight = -1.0f;

        for (int neighbor = 0; neighbor < 4; ++neighbor) {
            const int pixel_idx = Element.neighbor_indices[neighbor];
            const float weight = Element.neighbor_weights[neighbor];
            if (pixel_idx < 0 || pixel_idx >= CurrentDepthValues.Num() || weight <= 0.0f) {
                continue;
            }
            interpolated_depth += CurrentDepthValues[pixel_idx] * weight;
            depth_delta = FMath::Min(FMath::Abs(CurrentDepthValues[pixel_idx] - index_0_depth), depth_delta);
            weight_sum += weight;
            if (weight > max_weight) {
                max_weight = weight;
                normal_idx = pixel_idx;
            }
        }

        if (weight_sum <= 0.0f || interpolated_depth <= 0.0f || normal_idx < 0) {
            return;
        }

        interpolated_depth /= weight_sum;
        if (depth_delta > 4.0f){
            interpolated_depth = index_0_depth;
        }

        float detection_depth_square = interpolated_depth * interpolated_depth;
        float detection_depth = (Element.x * Element.x) 
                + (Element.y * Element.y) 
                + 1.0f;
        detection_depth *=  detection_depth_square;
        FLidarDetection new_detection = FLidarDetection(
                    interpolated_depth,
                    Element.x * interpolated_depth,
                    Element.y * interpolated_depth,
                    orenNayarModel(this->CurrentNormalVectors[normal_idx], Element.x, Element.y),// / (detection_depth * detection_depth)
                    Element.azimuth,
                    Element.elevation,
                    sqrt(detection_depth)
                );
        if(detection_depth < (this->Range * this->Range)){ // check if in range        
            ThreadDetections[Index] = new_detection;
            ValidDetectionFlags[Index] = 1;
        }
    });

    for (int32 Index = 0; Index < PatternSize; ++Index) {
        if (ValidDetectionFlags[Index]) {
            detection_array.push_back(ThreadDetections[Index]);
        }
    }

    UE_LOG(LogTemp, Warning, TEXT("ExtractPointCloud: detection_array size %i"), this->detection_array.size());
    
}

float ASolidStateLidar::orenNayarModel(FVector normal_vector, float x, float y){
    float sigma = 0.4f;
    float k_d = 279.0f;
    FVector ray = FVector(-x, -y, -1.0);
    ray.Normalize();
    normal_vector.Normalize();
    float sigma_square = sigma * sigma;
    float cos_alpha = FVector::DotProduct(normal_vector, ray);
    float sin_alpha = 1.0 - (cos_alpha * cos_alpha);
    float A = 1.0f - 0.5f * ((sigma_square) / (sigma_square + 0.33f));
    float B = 0.45f * ((sigma_square) / (sigma_square + 0.09f));
    float reflectivity_factor = (k_d * cos_alpha * A) + (k_d * B * sin_alpha);
    return reflectivity_factor;
}


void ASolidStateLidar::AddGaussianNoise(){
    std::normal_distribution<float> x_distribution(0.0f, this->XStandardDeviation);
    std::normal_distribution<float> y_distribution(0.0f, this->YStandardDeviation);
    std::normal_distribution<float> z_distribution(0.0f, this->ZStandardDeviation);
    ParallelFor(this->detection_array.size(), [&](int Index){
        this->detection_array[Index].point.x += x_distribution(generator); 
        this->detection_array[Index].point.y += y_distribution(generator); 
        this->detection_array[Index].point.z += z_distribution(generator); 
    });
}

void ASolidStateLidar::SendData(){
    this->Data.ResetMemory(this->points_per_channel); // allocate memory for the Data element based on the detection array size
    const size_t detection_count = detection_array.size();
    for(size_t i = 0; i < detection_count; i++){
        this->Data.WritePointSync(detection_array[i]); // write point to data
    }
    auto DataStream = GetDataStream(*this);
    DataStream.SerializeAndSend(*this, Data, DataStream.PopBufferFromPool());
}

void ASolidStateLidar::getScanPattern(){
    // initialize the pattern vector
    this->ScanPattern = std::vector<ScanPatternElement>();
    float VerticalResolution = this->VerticalFOV / (float)VerticalLayerCount;
    UE_LOG(LogTemp, Warning, TEXT("VerticalResolution: %f"), VerticalResolution);
            
    for(float azimuth_step = (-0.5 * HorizontalFOV) + (0.5 * HorizontalResolution); azimuth_step <= 0.5 * HorizontalFOV; azimuth_step += HorizontalResolution){
        for(float vertical_step = (-0.5 * VerticalFOV) + (0.5 * VerticalResolution); vertical_step <= 0.5 * VerticalFOV; vertical_step += VerticalResolution){
            double az_step_rad = UKismetMathLibrary::DegreesToRadians(azimuth_step);
            double alt_step_rad = UKismetMathLibrary::DegreesToRadians(vertical_step);

            double x = UKismetMathLibrary::Tan(az_step_rad);
            double y = UKismetMathLibrary::Tan(alt_step_rad);
            auto pixel_coords = World2Pixel(x, y, 1.0f);
            std::array<int, 4> neighbor_indices;
            std::array<float, 4> neighbor_weights;
            BuildBilinearInterpolationData(pixel_coords.first, pixel_coords.second, neighbor_indices, neighbor_weights);

            int pixel_index = neighbor_indices[0];
            if(pixel_index < 0 || pixel_index >= (this->ResolutionX * this->ResolutionY)){
                UE_LOG(LogTemp, Warning, TEXT("Unvalid Pixel detected: %i  for az %f and lat %f"), pixel_index, azimuth_step, vertical_step);
            }
            ScanPatternElement new_element = {
                pixel_index,
                neighbor_indices,
                neighbor_weights,
                static_cast<float>(x),
                static_cast<float>(y),
                static_cast<float>(az_step_rad),
                static_cast<float>(alt_step_rad)};
            this->ScanPattern.push_back(new_element);
        }
    }
}

void ASolidStateLidar::getScanPatternFromCSV(const std::string& filename) {
    this->ScanPattern.clear();

    std::ifstream inFile(filename);
    if (!inFile.is_open()) {
        UE_LOG(LogTemp, Error, TEXT("Failed to open file: %s"), *FString(filename.c_str()));
        return;
    }

    std::string line;
    bool skipHeader = true;
    while (std::getline(inFile, line)) {
        if (skipHeader) { skipHeader = false; continue; }

        std::stringstream ss(line);
        std::string value;
        float vals[3]; int k = 0;
        while (k < 3 && std::getline(ss, value, ',')) vals[k++] = std::stof(value);
        if (k < 3) continue;

        float x = vals[0], y = vals[1], z = vals[2];

        // Ensure a forward-facing ray and valid depth
        if (!FMath::IsFinite(x) || !FMath::IsFinite(y) || !FMath::IsFinite(z) || z <= 0.0f) continue;

        // (Optional) normalize direction; scale doesn’t matter for projection, but keeps numbers sane
        const float len = x;
        if (len <= 0.0f) continue;
        x /= len; y /= len; z /= len;

        auto pixelCoords = World2Pixel(y, z, x); // from world to pixel coordinates
        std::array<int, 4> neighbor_indices;
        std::array<float, 4> neighbor_weights;
        BuildBilinearInterpolationData(pixelCoords.first, pixelCoords.second, neighbor_indices, neighbor_weights);

        int idx = neighbor_indices[0];
        if (idx < 0) continue;

        float azimuth = UKismetMathLibrary::Atan2(y, x);
        float elevation = UKismetMathLibrary::Atan2(z, x);

        this->ScanPattern.push_back({
            idx,
            neighbor_indices,
            neighbor_weights,
            y / FMath::Max(1e-6f, x),
            z / FMath::Max(1e-6f, x),
            azimuth,
            elevation}); // x is here the z coordinate (from euler to camera coordinates)
    }
    inFile.close();

    UE_LOG(LogTemp, Warning, TEXT("Loaded %d scan pattern entries"), (int)this->ScanPattern.size());
}


void ASolidStateLidar::saveScanPattern(const std::string& filename) {
    std::ofstream outFile(filename);
    if (outFile.is_open()) {
        outFile << "x,y,z\n";
        for (const ScanPatternElement& Element : this->ScanPattern) {
            outFile << Element.x << "," << Element.y << "," << 1.0 << "\n";
        }
        outFile.close();
    } else {
        UE_LOG(LogTemp, Error, TEXT("Unable to open file to save scan pattern"));
    }
}

std::pair<float, float> ASolidStateLidar::World2Pixel(float x, float y, float depth){
    float aspect_ratio = (float)this->ResolutionY / (float)this->ResolutionX;
    float fov_rad = UKismetMathLibrary::DegreesToRadians(this->HorizontalFOV);
    float vfov_rad = 2.0 * UKismetMathLibrary::Atan(UKismetMathLibrary::Tan(fov_rad * 0.5) * aspect_ratio);
    
    float u = (-1.0 * x / (2.0 * depth * UKismetMathLibrary::Tan(fov_rad * 0.5))) + 0.5;
    float v = (-1.0 * y / (2.0 * depth * UKismetMathLibrary::Tan(vfov_rad * 0.5))) + 0.5;
    
    float pixelx = (u * (float)this->ResolutionX) - 0.5f;
    float pixely = (v * (float)this->ResolutionY) - 0.5f;

    if(pixely > this->ResolutionY || pixelx > this->ResolutionX || pixely < 0 || pixelx < 0){
        UE_LOG(LogTemp, Warning, TEXT("pixels outside resolution: %f %f for  u, v: %f %f"), pixelx, pixely, u, v);
    }
    
    return {pixelx, pixely};
}

void ASolidStateLidar::BuildBilinearInterpolationData(
    float PixelX,
    float PixelY,
    std::array<int, 4>& OutIndices,
    std::array<float, 4>& OutWeights)
{
    OutIndices.fill(-1);
    OutWeights.fill(0.0f);

    if (ResolutionX <= 0 || ResolutionY <= 0)
    {
        return;
    }
    const int X0 = FMath::FloorToInt(PixelX);
    const int Y0 = FMath::FloorToInt(PixelY);
    const int X1 = FMath::Min(X0 + 1, ResolutionX - 1);
    const int Y1 = FMath::Min(Y0 + 1, ResolutionY - 1);

    const float Dx = PixelX - static_cast<float>(X0);
    const float Dy = PixelY - static_cast<float>(Y0);

    const float W00 = (1.0f - Dx) * (1.0f - Dy);
    const float W10 = Dx * (1.0f - Dy);
    const float W01 = (1.0f - Dx) * Dy;
    const float W11 = Dx * Dy;

    OutIndices[0] = PixelCoords2Index(X0, Y0);
    OutIndices[1] = PixelCoords2Index(X1, Y0);
    OutIndices[2] = PixelCoords2Index(X0, Y1);
    OutIndices[3] = PixelCoords2Index(X1, Y1);

    OutWeights[0] = W00;
    OutWeights[1] = W10;
    OutWeights[2] = W01;
    OutWeights[3] = W11;
}

int ASolidStateLidar::PixelCoords2Index(int pixelx, int pixely){
    if (pixelx < 0 || pixely < 0 || pixelx >= this->ResolutionX || pixely >= this->ResolutionY) return -1;
    return (pixely * this->ResolutionX) + pixelx;
}

std::pair<int, int> ASolidStateLidar::calculateTextureResolution(){
    float fov_rad = UKismetMathLibrary::DegreesToRadians(this->HorizontalFOV);
    float vfov_rad = UKismetMathLibrary::DegreesToRadians(this->VerticalFOV);
    float VerticalResolution = VerticalFOV / (float)VerticalLayerCount;

    float u_step_size = UKismetMathLibrary::Tan(UKismetMathLibrary::DegreesToRadians(this->HorizontalResolution));
    float v_step_size = UKismetMathLibrary::Tan(UKismetMathLibrary::DegreesToRadians(VerticalResolution));
    float min_step_size = u_step_size > v_step_size ? v_step_size : u_step_size;
    UE_LOG(LogTemp, Warning, TEXT("step size %f %f"), u_step_size, v_step_size);

    float u = UKismetMathLibrary::Tan(fov_rad / 2.0);
    float v = UKismetMathLibrary::Tan(vfov_rad / 2.0);
    UE_LOG(LogTemp, Warning, TEXT("u v %f %f"), u, v);
    int resolution_x = int((u / min_step_size) * 1.1);
    int resolution_y = int((v / min_step_size) * 1.1) + 100;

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

float ASolidStateLidar::Color2Depth(FColor& color){
    float depth_value = (float)static_cast<int>(color.R)
                + ((float)static_cast<int>(color.G) * 256.0)
                + ((float)static_cast<int>(color.B) * 256.0 * 256.0);
    depth_value *= 1000.0 / (256.0 * 256.0 * 256.0 - 1.0);
    return depth_value;
}

void ASolidStateLidar::CaptureNormalBuffer() {
    if (!CaptureComponent2D_Normals || !RenderTargetNormals) return;
    FTextureRenderTargetResource* RT = RenderTargetNormals->GameThread_GetRenderTargetResource();
    if (!RT) return;

    FReadSurfaceDataFlags Flags(RCM_UNorm);
    Flags.SetLinearToGamma(false);

    if (!RT->ReadPixels(NormalPixels, Flags)) return;

    const int32 Num = NormalPixels.Num();
    ParallelFor(Num, [this](int32 i){
        const FColor& c = NormalPixels[i];
        const float nx = (c.R / 255.0f) * 2.0f - 1.0f;
        const float ny = (c.G / 255.0f) * 2.0f - 1.0f;
        const float nz = (c.B / 255.0f) * 2.0f - 1.0f;
        CurrentNormalVectors[i] = FVector(nx, ny, nz);
    });
}
