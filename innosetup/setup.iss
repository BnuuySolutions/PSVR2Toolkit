#define MyAppRootDir ".."
#define MyAppName "PlayStation VR2 Toolkit"
#define MyAppVersion "1.0.0-experimental-5"
#define MyAppPublisher "Bnuuy Solutions"
#define MyAppURL "https://github.com/BnuuySolutions/PSVR2Toolkit"
#define MyAppExeName "psvr2_toolkit_app.exe"
#define DoubleAmp(Value) StringChange(Value, "&", "&&")
#define EscapeConstArgument(Value) StringChange(StringChange(StringChange(Value, "%", "%25"), ",", "%2c"), "}", "%7d")

#ifndef ArtifactsDir
  #define ArtifactsDir MyAppRootDir + "\out\build\x64-release\bin"
#endif

[Setup]
AppId={{84CABE7A-6892-40C0-8DF1-06641B316A9E}
AppName={#MyAppName}
AppVersion={#MyAppVersion}
AppPublisher={#MyAppPublisher}
AppPublisherURL={#MyAppURL}
AppSupportURL={#MyAppURL}
AppUpdatesURL={#MyAppURL}
DefaultDirName={autopf}\{#MyAppName}
SetupIconFile={#MyAppRootDir}\assets\Icon.ico
UninstallDisplayName={#MyAppName}
UninstallDisplayIcon={app}\{#MyAppExeName}
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
SetupArchitecture=x64
DisableProgramGroupPage=yes
LicenseFile={#MyAppRootDir}\LICENSE
OutputDir={#ArtifactsDir}\setup
OutputBaseFilename=Install PlayStation VR2 Toolkit
SolidCompression=yes
WizardStyle=modern dynamic

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
Source: "{#ArtifactsDir}\driver_playstation_vr2.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#ArtifactsDir}\{#MyAppExeName}"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#ArtifactsDir}\SDL3.dll"; DestDir: "{app}"; Flags: ignoreversion
; NOTE: Don't use "Flags: ignoreversion" on any shared system files.

[Icons]
Name: "{autoprograms}\{#MyAppName}"; Filename: "{app}\{#MyAppExeName}"
Name: "{autodesktop}\{#MyAppName}"; Filename: "{app}\{#MyAppExeName}"; Tasks: desktopicon

[Run]
Filename: "{app}\{#MyAppExeName}"; Description: "{cm:LaunchProgram,{#DoubleAmp(MyAppName)}}"; Flags: nowait postinstall skipifsilent

