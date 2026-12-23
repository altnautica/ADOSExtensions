/**
 * @altnautica/plugin-sdk. TypeScript SDK for ADOS Mission Control
 * plugins. Provides the wire protocol shape, the postMessage transport,
 * the high-level `PluginContext`, and the `definePlugin` lifecycle
 * helper. Test harnesses live at `@altnautica/plugin-sdk/harness`.
 */

export {
  HostError,
  PROTOCOL_VERSION,
  TELEMETRY_TOPICS,
  type RpcEnvelope,
  type RpcError,
  type EnvelopeType,
  type TelemetryTopic,
  type BatterySample,
} from "./protocol";

export {
  createWindowTransport,
  MemoryTransport,
  type Transport,
} from "./transport";

export { PluginClient, CAPABILITY_TOKEN_EVENT, type RequestCapability } from "./client";

export {
  createPluginContext,
  type CreateContextOptions,
  type PluginContext,
  type PluginMount,
  parseMount,
  type NotificationPayload,
  type RecordingMark,
  type MissionUpdate,
  type PerceptionTier,
  type PerceptionTierInfo,
  type PerceptionLockState,
  type PerceptionBoundingBox,
  type PerceptionDetection,
  type PerceptionDetectionBatch,
  type PerceptionSessionHealth,
  VIDEO_OVERLAY_PROPS_EVENT,
  isVideoOverlayHostProps,
  type VideoOverlayHostProps,
  type VideoOverlayDetections,
  type VideoOverlayDetectionItem,
  type VideoOverlayRenderedRect,
} from "./api";

export {
  definePlugin,
  type DefinePluginOptions,
  type PluginInfo,
  type PluginInstance,
  type PluginLifecycle,
} from "./definePlugin";

export {
  contributesModel,
  type PluginContributes,
  type PluginParameterContribution,
  type ParameterSchema,
  type ParameterSchemaType,
  type ParameterWidget,
  type ParameterBinding,
  type ParameterUi,
  type PluginTabContribution,
  type NodeProfile,
  type PluginSettingsContribution,
  type PluginModelContribution,
  type PluginModelBoardVariant,
  type PluginEntrypointContribution,
  type PluginMissionTemplateContribution,
  type PluginMapOverlayContribution,
  type PluginSkillContribution,
  type SkillCategory,
  type SkillArmRequirement,
  type PluginSlotContribution,
  type PluginSlotName,
  PLUGIN_SLOTS,
  type SafetyClass,
  type PluginManifest,
  type AgentBlock,
  type AgentContributes,
  type GcsBlock,
  type GcsContributes,
  type McpTool,
} from "./manifest";

export {
  validateValue,
  clampValue,
  inferWidget,
  resolveBinding,
  defaultFor,
  PARAMETER_WIDGETS,
  PARAMETER_BINDINGS,
  type ValidationResult,
} from "./parameters";

export {
  evaluateCondition,
  resolveScale,
  invertScale,
  VISUAL_ROLES,
  PALETTE_RAMPS,
  DIAGRAM_TONES,
  DIAGRAM_WIDTH,
  DIAGRAM_HEIGHT,
  DIAGRAM_MAX_SHAPES,
  type SettingValue,
  type SettingValues,
  type SettingCondition,
  type SettingOption,
  type SettingsPreset,
  type SettingsVisual,
  type BoundVisual,
  type BoundVisualKind,
  type LiveReading,
  type StepsVisual,
  type VisualStep,
  type DiagramVisual,
  type DiagramShape,
  type DiagramNumber,
  type DiagramScale,
  type DiagramTone,
  type PaletteRamp,
} from "./settings";

export { SampleClock, STALE_AFTER_MS, agentTimestampOf } from "./sample-clock";
