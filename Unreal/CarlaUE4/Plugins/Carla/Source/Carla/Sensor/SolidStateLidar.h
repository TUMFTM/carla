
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
#include "EngineUtils.h" 

#include <compiler/disable-ue4-macros.h>
#include <carla/sensor/data/LidarData.h>
#include <compiler/enable-ue4-macros.h>
#include <vector>
#include <random>
#include <string>
#include <array>

//#include "MechanicalLidar.h"

#include "SolidStateLidar.generated.h"


UCLASS()
class CARLA_API ASolidStateLidar : public ASensor
{
using FLidarData = carla::sensor::data::LidarData;
using FLidarDetection = carla::sensor::data::LidarDetection;
    GENERATED_BODY()

public:

    ASolidStateLidar(const FObjectInitializer &ObjectInitializer);
    
    static FActorDefinition GetSensorDefinition();

    void Set(const FActorDescription &Description) override;

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetHorizontalFOV(float NewHorizontalFOV);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetVerticalFOV(float NewVerticalFOV);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetHorizontalResolution(float NewHorizontalResolution);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetVerticalLayerCount(int NewVerticalLayerCount);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetRange(float NewRange);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetXStandardDeviation(float NewXStandardDeviation);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetYStandardDeviation(float NewYStandardDeviation);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetZStandardDeviation(float NewZStandardDeviation);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetScanPatternFolder(FString NewScanPatternPath);

    UFUNCTION(BlueprintCallable, Category = "SolidStateLidar")
    void SetScanPatternOutput(FString NewScanPatternOutput);

protected:

    void BeginPlay() override;

    // virtual void PrePhysTick(float DeltaTime) override;
    virtual void PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaTime) override;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SolidStateLidar")
    float Range = 250;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    float HorizontalFOV = 120;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    float VerticalFOV = 40;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    int VerticalLayerCount = 128;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    float HorizontalResolution = 0.1;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    float XStandardDeviation = 0.05; // float because double precision is not necessary for our usecase, x = depth
    
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    float YStandardDeviation = 0.03; // depth varies a bit more than the other dimensions

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    float ZStandardDeviation = 0.03; // depth varies a bit more than the other dimensions 

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    FString ScanPatternPath = ""; // path to the scan pattern

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SolidStateLidar")
    FString ScanPatternOutput = ""; // path to save the scan pattern

private:
    // Initialize the sensor
    void InitializeSensor();

    // Capture shader outputs
    int CallCount = 0;
    void ExtractPointCloud();
    void CaptureDepthBuffer();
    void CaptureNormalBuffer();
    void AddGaussianNoise(); // applies noise to the lidar detections (array)
    void SendData(); // triggers sending the data to the client
    //void ignoreParent(USceneCaptureComponent2D* CaptureComponent);

    std::vector<FLidarDetection> detection_array;
    FLidarData Data;

    void ReadRenderTarget(UTextureRenderTarget2D* RenderTarget, TArray<FColor>& OutImageData);
    void getScanPattern();
    void getScanPatternFromCSV(const std::string& filename);
    void saveScanPattern(const std::string& filename);
    bool inHorizontalFOV(float X, float Y);
    float orenNayarModel(FVector normal_vector, float x, float y);
    float Color2Depth(FColor& color);

    // Helper Functions:
    std::pair<float, float> World2Pixel(float x, float y, float depth);
    void BuildBilinearInterpolationData(
        float PixelX,
        float PixelY,
        std::array<int, 4>& OutIndices,
        std::array<float, 4>& OutWeights);
    int PixelCoords2Index(int pixelx, int pixely);
    std::pair<int, int> calculateTextureResolution();


    FCriticalSection CriticalSolidStateLidarSection; // for thread safety

     // Camera component to capture the scene
    UPROPERTY()
    USceneCaptureComponent2D* CaptureComponent2D;
    UPROPERTY()
    UTextureRenderTarget2D* RenderTargetDepth;
    UPROPERTY()
    UMaterial* DepthMaterial;
    UPROPERTY()
    USceneCaptureComponent2D* CaptureComponent2D_Normals;
    UPROPERTY()
    UTextureRenderTarget2D* RenderTargetNormals;
    UMaterial* NormalMaterial;

    TArray<FColor> RGBValues_Depth;
    TArray<FFloat16Color> Shader_Depth;

    TArray<float> CurrentDepthValues;
    TArray<FVector> CurrentNormalVectors;

    TArray<FFloat16Color> DepthPixels;
    TArray<FColor> NormalPixels;

    std::default_random_engine generator;
    

    std::vector<uint32_t> points_per_channel;

    int PointsPerLayer = -1;
    int ResolutionX = 0;
    int ResolutionY = 0;

    std::atomic<bool> bIsRunning{false};

    struct ScanPatternElement{
        int image_index;
        std::array<int, 4> neighbor_indices;
        std::array<float, 4> neighbor_weights;
        float x;
        float y;
        float azimuth;
        float elevation;
    };
    std::vector<ScanPatternElement> ScanPattern;

    const int max_resolution = 4096;
    static int GPU_LidarCounter;
};
