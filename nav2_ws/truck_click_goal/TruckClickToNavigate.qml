import QtQuick 2.12
import QtQuick.Controls 2.5
import QtQuick.Layouts 1.12

ColumnLayout {
  width: 300
  Layout.minimumWidth: 300
  Layout.minimumHeight: 430
  spacing: 12
  Label {
    text: "Choose a destination on the floor"
    font.bold: true
    wrapMode: Text.WordWrap
    Layout.fillWidth: true
  }
  Switch {
    text: "Click to navigate"
    onToggled: TruckClickToNavigate.SetEnabled(checked)
  }
  Label {
    text: "Switch on, then left-click the floor. Dragging still moves the camera. A new click replaces the current goal."
    wrapMode: Text.WordWrap
    Layout.fillWidth: true
  }
  Label {
    text: "Status: " + TruckClickToNavigate.status
    wrapMode: Text.WordWrap
    font.bold: true
    Layout.fillWidth: true
  }
  Button {
    text: "Stop truck"
    onClicked: TruckClickToNavigate.Stop()
    Layout.fillWidth: true
  }
  Label {
    text: "Each goal arms the truck. It localizes with the LiDAR and BNO055 only and plans around obstacles the LiDAR has seen; clicks on seen obstacles or outside the planning area are rejected."
    wrapMode: Text.WordWrap
    Layout.fillWidth: true
  }
  Item { Layout.fillHeight: true }
}
