```{csv-table}
**Extension**: {{ extension_version }},**Documentation Generated**: {sub-ref}`today`
```

# Settings

## app.runLoopsGlobal.syncToPresent
- **Default Value**: false
- **Description**: Do not sync threads to the present thread.

## app.runLoopsGlobal.capAsyncRenderingToMainRate
- **Default Value**: false (enabled by Isaac Sim Full)
- **Description**: When async rendering and the main loop's rate limit are enabled, cap timer-paced, rate-limited render loops at the main loop's frequency. The cap applies when both loops are in automatic mode. Present-synchronized loops keep their configured target rate. The cap has no effect when the render loop's rate is already at or below the main loop's rate. Occasional late main-loop frames can shift the two loops' timing, so the render thread may spin at up to a full core for tens of seconds before recovering. It never uses more CPU than without the cap.

## app.runLoops.main.rateLimitEnabled
- **Default Value**: true
- **Description**: Set to `true` to enable rate limiting for the main run loop.

## app.runLoops.main.rateLimitFrequency
- **Default Value**: 120
- **Description**: Rate-limit frequency in Hz for the main run loop.

## app.runLoops.main.rateLimitUseBusyLoop
- **Default Value**: false
- **Description**: Set to `true` to use a busy loop for the main run loop.

## app.runLoops.present.rateLimitEnabled
- **Default Value**: true
- **Description**: Set to `true` to enable rate limiting for the present run loop.

## app.runLoops.present.rateLimitFrequency
- **Default Value**: 60
- **Description**: Rate-limit frequency in Hz for the present run loop.

## app.runLoops.present.rateLimitUseBusyLoop
- **Default Value**: false
- **Description**: Set to `true` to use a busy loop for the present run loop.

## app.runLoops.rendering_0.rateLimitEnabled
- **Default Value**: true
- **Description**: Set to `true` to enable rate limiting for the rendering run loop.

## app.runLoops.rendering_0.rateLimitFrequency
- **Default Value**: 120
- **Description**: Rate-limit frequency in Hz for the rendering run loop.

## app.runLoops.rendering_0.rateLimitUseBusyLoop
- **Default Value**: false
- **Description**: Set to `true` to use a busy loop for the rendering run loop.
