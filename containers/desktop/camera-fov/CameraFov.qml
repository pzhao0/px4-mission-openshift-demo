import QtQuick 2.9
import QtQuick.Controls 2.1

CheckBox {
    text: "Camera FOV"
    checked: false
    onClicked: CameraFov.setShown(checked)
}
