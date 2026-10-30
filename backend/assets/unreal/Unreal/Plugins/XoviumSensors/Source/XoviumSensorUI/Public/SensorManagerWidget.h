#pragma once
#include "Blueprint/UserWidget.h"
#include "Components/ComboBoxString.h"
#include "SensorManagerWidget.generated.h"

class USensorManagerComponent;
class UEditableTextBox;
class UCheckBox;
class UTextBlock;
class UButton;
class UVerticalBox;
class UImage;
class USizeBox;
class UTexture2D;
struct FImageMeasurement;
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnSensorPanelClosed);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnSensorFlightRoutingAction,FName,Action,const FString&,ConfigurationJson);

/** A native UMG layout keeps the small diagnostic panel usable without editor-generated UI assets. */
UCLASS()
class XOVIUMSENSORUI_API USensorManagerWidget : public UUserWidget
{
    GENERATED_BODY()
public:
    void SetManager(USensorManagerComponent* InManager);
    /** Optional host-owned flight integration; UI/Core have no PX4 dependency. */
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnSensorFlightRoutingAction OnFlightRoutingAction;
    void SetFlightRoutingText(const FString& ConfigurationJson,const FString& Status,bool bUpdateFields);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnSensorPanelClosed OnCloseRequested;
protected:
    virtual TSharedRef<SWidget> RebuildWidget() override;
    virtual void NativeConstruct() override;
    virtual void NativeDestruct() override;
    virtual FReply NativeOnPreviewKeyDown(const FGeometry& Geometry, const FKeyEvent& Event) override;
private:
    UButton* Button(UVerticalBox* Parent, const FString& Label);
    void Field(UVerticalBox* Parent, FName Key, const FString& Label);
    void Refresh();
    void UpdateImagePreview(const FImageMeasurement& Image);
    void FillFields();
    void FillEnvironment();
    UFUNCTION() void ApplyEnvironment();
    UFUNCTION() void ApplyWaterCurrent();
    UFUNCTION() void SelectionChanged(FString Selection, ESelectInfo::Type Type);
    UFUNCTION() void AddSensor();
    UFUNCTION() void Remove();
    UFUNCTION() void Apply();
    UFUNCTION() void Reset();
    UFUNCTION() void TriggerSelected();
    UFUNCTION() void TriggerGroup();
    UFUNCTION() void ArmTouch();
    UFUNCTION() void DisarmTouch();
    UPROPERTY() TObjectPtr<UButton> TouchArmButton;
    UPROPERTY() TObjectPtr<UButton> TouchDisarmButton;
    UFUNCTION() void PlayAudio();
    UFUNCTION() void StopAudio();
    UPROPERTY() TObjectPtr<UButton> AudioPlayButton;
    UPROPERTY() TObjectPtr<UButton> AudioStopButton;
    void RequestCapture(bool bGroup);
    UPROPERTY() TObjectPtr<UButton> TriggerButton;
    UPROPERTY() TObjectPtr<UButton> TriggerGroupButton;
    UFUNCTION() void Save();
    UFUNCTION() void Load();
    UFUNCTION() void ImportSdf();
    UFUNCTION() void ApplyFlightRouting();
    UFUNCTION() void SaveFlightRouting();
    UFUNCTION() void LoadFlightRouting();
    UPROPERTY() TObjectPtr<UTextBlock> FlightRoutingStatus;
    UPROPERTY() TObjectPtr<UVerticalBox> FlightRoutingBox;
    UFUNCTION() void StartRecording();
    UFUNCTION() void StopRecording();
    void RefreshRecording();
    UPROPERTY() TObjectPtr<UTextBlock> RecordingStatus;
    UFUNCTION() void Close();
    UPROPERTY() TObjectPtr<USensorManagerComponent> Manager;
    UPROPERTY() TObjectPtr<UComboBoxString> Selection;
    UPROPERTY() TObjectPtr<UCheckBox> Enabled;
    UPROPERTY() TObjectPtr<UComboBoxString> AddKind;
    UPROPERTY() TObjectPtr<UImage> Preview;
    UPROPERTY() TObjectPtr<UTexture2D> PreviewTexture;
    UPROPERTY() TObjectPtr<USizeBox> PreviewBox;
    UPROPERTY() TMap<FName, TObjectPtr<UVerticalBox>> Rows;
    UPROPERTY() TObjectPtr<UTextBlock> Diagnostics;
    UPROPERTY() TObjectPtr<UTextBlock> Notice;
    UPROPERTY() TMap<FName, TObjectPtr<UEditableTextBox>> Fields;
    TMap<FString, FString> Options;
    TArray<FString> PreviousOptions;
    FString SelectedId;
    FString PendingSelection;
    bool bRefreshSelection = false;
    FTimerHandle RefreshTimer;
};
