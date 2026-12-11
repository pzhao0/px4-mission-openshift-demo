{{- define "survey.stagingJob" -}}
{{ printf "%s-stage-%v-%s" .Release.Name (.Values.stageRevision | default .Release.Revision) (toJson .Values.survey.externalModel | sha256sum | trunc 12) }}
{{- end -}}
