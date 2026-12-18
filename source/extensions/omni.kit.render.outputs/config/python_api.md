# Public API for module omni.kit.render.outputs:

## Functions

- def set_render_output(viewport_api: ViewportAPI, product_path: str, render_var_path: str) -> bool
- def clear_render_output(viewport_api: ViewportAPI) -> bool
- def get_render_output(viewport_api: ViewportAPI) -> tuple[str, str] | None
- def get_render_output_status(viewport_api: ViewportAPI) -> str
