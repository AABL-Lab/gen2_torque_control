// Unattended run of Kinova's SDK_GEN2_1_5_1_install64 (Qt Installer
// Framework 2.0): clicks through every page with the defaults, installs to
// /opt/kinova, accepts the license (the same one installSDK64.sh would show
// you interactively).

function Controller() {
    installer.autoRejectMessageBoxes();
    installer.installationFinished.connect(function () {
        gui.clickButton(buttons.NextButton);
    });
}

function next() { gui.clickButton(buttons.NextButton); }

Controller.prototype.WelcomePageCallback = function () { gui.clickButton(buttons.NextButton, 3000); };
Controller.prototype.CredentialsPageCallback = next;
Controller.prototype.IntroductionPageCallback = next;

Controller.prototype.TargetDirectoryPageCallback = function () {
    gui.currentPageWidget().TargetDirectoryLineEdit.setText("/opt/kinova");
    next();
};

Controller.prototype.ComponentSelectionPageCallback = function () {
    gui.currentPageWidget().selectAll();
    next();
};

Controller.prototype.LicenseAgreementPageCallback = function () {
    gui.currentPageWidget().AcceptLicenseRadioButton.setChecked(true);
    next();
};

Controller.prototype.StartMenuDirectoryPageCallback = next;
Controller.prototype.ReadyForInstallationPageCallback = next;

Controller.prototype.FinishedPageCallback = function () {
    gui.clickButton(buttons.FinishButton);
};
