ARG BASE_IMAGE
FROM ${BASE_IMAGE}
COPY --chmod=0444 model.onnx /models/model.onnx
COPY notices/ /usr/share/doc/px4-survey-model/
USER 1001
