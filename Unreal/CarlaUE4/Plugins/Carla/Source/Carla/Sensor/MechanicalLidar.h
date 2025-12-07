
#pragma once

#include "Carla/Sensor/Sensor.h"
#include "CoreMinimal.h"
#include "Carla/Actor/ActorDefinition.h"
#include "Carla/Actor/ActorDescription.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Carla/Sensor/PixelReader.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

#include <compiler/disable-ue4-macros.h>
#include <carla/sensor/data/LidarData.h>
#include <compiler/enable-ue4-macros.h>
#include <vector>

#include "MechanicalLidar.generated.h"


UCLASS()
class CARLA_API AMechanicalLidar : public ASensor
{
using FLidarData = carla::sensor::data::LidarData;
using FLidarDetection = carla::sensor::data::LidarDetection;
    GENERATED_BODY()

public:

    AMechanicalLidar(const FObjectInitializer &ObjectInitializer);
    
    static FActorDefinition GetSensorDefinition();

    void Set(const FActorDescription &Description) override;
    
    void SetOwner(AActor *NewOwner) override;

    UFUNCTION(BlueprintCallable, Category = "MechanicalLidar")
    void SetHorizontalFOV(float NewHorizontalFOV);

    UFUNCTION(BlueprintCallable, Category = "MechanicalLidar")
    void SetVerticalFOV(float NewVerticalFOV);

    UFUNCTION(BlueprintCallable, Category = "MechanicalLidar")
    void SetHorizontalResolution(float NewHorizontalResolution);

    UFUNCTION(BlueprintCallable, Category = "MechanicalLidar")
    void SetVerticalLayerCount(int NewVerticalLayerCount);

    UFUNCTION(BlueprintCallable, Category = "MechanicalLidar")
    void SetRange(float NewRange);

    UFUNCTION(BlueprintCallable, Category = "MechanicalLidar")
    void SetRotationFrequency(float NewFrequency);

protected:

    void BeginPlay() override;

    // virtual void PrePhysTick(float DeltaTime) override;
    virtual void PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaTime) override;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="MechanicalLidar")
    float Range = 250;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="MechanicalLidar")
    float HorizontalFOV = 360;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="MechanicalLidar")
    float VerticalFOV = 40;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="MechanicalLidar")
    int VerticalLayerCount = 128;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="MechanicalLidar")
    float HorizontalResolution = 0.1;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="MechanicalLidar")
    float RotationFrequency = 10.0f;

private:
    // Initialize the sensor
    void InitializeSensor();

    // Capture shader outputs
    int CallCount = 0;
    void ExtractPointCloud();
    void CaptureDepthBuffer(
        USceneCaptureComponent2D* component,
        UTextureRenderTarget2D* target,
        TArray<FFloat16Color>& DepthBuffer,
        int offset,
        int start_index, int end_index);
    void ignoreParent(USceneCaptureComponent2D* CaptureComponent);

    FLidarData Data;

    void ReadRenderTarget(UTextureRenderTarget2D* RenderTarget, TArray<FColor>& OutImageData);
    void getScanPattern();
    bool inHorizontalFOV(float X, float Y);

    // Helper Functions:
    std::pair<int, int> World2Pixel(float x, float y, float depth);
    int PixelCoords2Index(int pixelx, int pixely);
    std::pair<int, int> calculateTextureResolution();
    FVector getWorldPosition(float azimuth, float altitude);


    FCriticalSection CriticalSolidStateLidarSection; // for thread safety

     // Camera component to capture the scene
    UPROPERTY()
    UTextureRenderTarget2D* RenderTargetDepth0;
    UPROPERTY()
    UTextureRenderTarget2D* RenderTargetDepth120;
    UPROPERTY()
    UTextureRenderTarget2D* RenderTargetDepth240;
    UPROPERTY()
    USceneCaptureComponent2D* CaptureComponent0;
    UPROPERTY()
    USceneCaptureComponent2D* CaptureComponent120;
    UPROPERTY()
    USceneCaptureComponent2D* CaptureComponent240;
    UPROPERTY()
    UMaterial* DepthMaterial;

    TArray<FFloat16Color> DepthPixels_0;
    TArray<FFloat16Color> DepthPixels_120;
    TArray<FFloat16Color> DepthPixels_240;

    TArray<float> CurrentDepthValues;
    int offset120 = 0;
    int offset240 = 0;

    std::vector<uint32_t> points_per_channel;

    int PointsPerLayer = -1;
    int ResolutionX = 0;
    int ResolutionY = 0;

    std::atomic<bool> bIsRunning{false};

    struct ScanPatternElement{
        int image_index;
        float x;
        float y;
        float z;
        float azimuth;
        float elevation;
    };
    std::vector<ScanPatternElement> ScanPattern;
    int scan_start_0 = 0;
    int scan_start_120 = -1;
    int scan_start_240 = -1;

    const int max_resolution = 4096;
    static int GPU_LidarCounter;
    float current_delta_time = -1.0;
};
