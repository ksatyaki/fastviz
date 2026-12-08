//! egui glue: holds the egui context, the winit-side input bridge, and the
//! wgpu-side renderer.
//!
//! The drawing flow is split in two so the app can keep its mutable borrows
//! tidy:
//!
//! 1. `run_ui` — calls `egui::Context::run`, which is where buttons /
//!    checkboxes mutate the app state. Produces a `FullOutput` for the GPU.
//! 2. `render` — invoked from inside `Renderer::render`'s overlay closure;
//!    uploads textures and records draw calls into the shared encoder.
//!
//! The UI is only rebuilt when something it shows changes (see `main.rs`).
//! In between, `render` reuses the triangles already on the GPU. When nothing
//! is drawn over the 3D view, the UI is painted into its own texture once per
//! rebuild, and each frame just copies the panel strips from it into the
//! window — a plain memory copy instead of repainting every panel pixel.

use egui::{FullOutput, ViewportId};
use renderer::OverlayContext;
use winit::window::Window;

pub struct EguiState {
    pub ctx: egui::Context,
    pub winit: egui_winit::State,
    pub renderer: egui_wgpu::Renderer,
    /// Triangles of the last UI build, already uploaded to the GPU.
    primitives: Vec<egui::ClippedPrimitive>,
    /// Size and scale they were built for.
    screen_size: [u32; 2],
    pixels_per_point: f32,
    /// Bumped on every UI build.
    build: u64,
    /// Something (popup, tooltip, window) is drawn over the 3D view, so the
    /// UI must be blended over each frame instead of copied.
    over_scene: bool,
    /// Cached UI pixels, and the build they hold (`None` = stale).
    cache: Option<(wgpu::Texture, [u32; 2])>,
    cache_build: Option<u64>,
    /// Font/texture deltas to free once this frame's draws are recorded.
    pending_free: Vec<egui::TextureId>,
}

impl EguiState {
    pub fn new(window: &Window, device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let ctx = egui::Context::default();
        ctx.set_pixels_per_point(window.scale_factor() as f32);

        let winit = egui_winit::State::new(
            ctx.clone(),
            ViewportId::ROOT,
            window,
            Some(window.scale_factor() as f32),
            None,
            None,
        );

        let renderer = egui_wgpu::Renderer::new(device, color_format, None, 1, false);

        EguiState {
            ctx,
            winit,
            renderer,
            primitives: Vec::new(),
            screen_size: [0, 0],
            pixels_per_point: 1.0,
            build: 0,
            over_scene: true,
            cache: None,
            cache_build: None,
            pending_free: Vec::new(),
        }
    }

    pub fn handle_event(
        &mut self,
        window: &Window,
        event: &winit::event::WindowEvent,
    ) -> egui_winit::EventResponse {
        self.winit.on_window_event(window, event)
    }

    /// Run the UI closure and produce a `FullOutput`. The ctx is cloned so
    /// the closure body can mutate state borrowed from elsewhere on `self`.
    pub fn run_ui<F>(&mut self, window: &Window, mut ui: F) -> FullOutput
    where
        F: FnMut(&egui::Context),
    {
        let raw_input = self.winit.take_egui_input(window);
        let ctx = self.ctx.clone();
        let full_output = ctx.run(raw_input, |c| ui(c));
        self.winit
            .handle_platform_output(window, full_output.platform_output.clone());
        full_output
    }

    /// Record the UI on top of the 3D frame. `new_output` is `Some` when the
    /// UI was rebuilt this frame; `None` reuses the last build. `scene_px` is
    /// the 3D view's area (x, y, w, h in pixels); everything outside it is UI.
    pub fn render(
        &mut self,
        mut overlay: OverlayContext<'_>,
        new_output: Option<FullOutput>,
        scene_px: [u32; 4],
    ) {
        let size = [overlay.surface_config.width, overlay.surface_config.height];

        if let Some(out) = new_output {
            let ppp = out.pixels_per_point;
            // Does anything reach into the 3D view? (Shrunk by a pixel so the
            // panels' own edges don't count.)
            let scene_pts = egui::Rect::from_min_size(
                egui::pos2(scene_px[0] as f32 / ppp, scene_px[1] as f32 / ppp),
                egui::vec2(scene_px[2] as f32 / ppp, scene_px[3] as f32 / ppp),
            )
            .shrink(1.0);
            self.over_scene = out.shapes.iter().any(|cs| {
                let r = cs.shape.visual_bounding_rect().intersect(cs.clip_rect);
                r.is_positive() && r.intersects(scene_pts)
            });

            self.primitives = self.ctx.tessellate(out.shapes, ppp);
            for (id, image_delta) in &out.textures_delta.set {
                self.renderer
                    .update_texture(overlay.device, overlay.queue, *id, image_delta);
            }
            self.screen_size = size;
            self.pixels_per_point = ppp;
            self.renderer.update_buffers(
                overlay.device,
                overlay.queue,
                overlay.encoder,
                &self.primitives,
                &self.screen(),
            );
            self.pending_free = out.textures_delta.free;
            self.build += 1;
        }

        let copy = overlay.surface_copy_dst && !self.over_scene && self.screen_size == size;
        if copy {
            self.paint_cache(&mut overlay, size);
            self.copy_panels(&mut overlay, size, scene_px);
        } else {
            self.paint(overlay.encoder, overlay.view, wgpu::LoadOp::Load);
        }

        for id in self.pending_free.drain(..) {
            self.renderer.free_texture(&id);
        }
    }

    fn screen(&self) -> egui_wgpu::ScreenDescriptor {
        egui_wgpu::ScreenDescriptor {
            size_in_pixels: self.screen_size,
            pixels_per_point: self.pixels_per_point,
        }
    }

    /// Draw the current build's triangles into `view`.
    fn paint(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        view: &wgpu::TextureView,
        load: wgpu::LoadOp<wgpu::Color>,
    ) {
        let rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("egui"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
        });
        self.renderer.render(
            &mut rpass.forget_lifetime(),
            &self.primitives,
            &self.screen(),
        );
    }

    /// Make sure the cache texture holds the current build.
    fn paint_cache(&mut self, overlay: &mut OverlayContext<'_>, size: [u32; 2]) {
        if self.cache.as_ref().map(|(_, s)| *s) != Some(size) {
            let tex = overlay.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("egui-cache"),
                size: wgpu::Extent3d {
                    width: size[0],
                    height: size[1],
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: overlay.surface_config.format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            });
            self.cache = Some((tex, size));
            self.cache_build = None;
        }
        if self.cache_build == Some(self.build) {
            return;
        }
        let (tex, _) = self.cache.as_ref().unwrap();
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        // Same background as the 3D pass, so panel pixels match exactly.
        self.paint(
            overlay.encoder,
            &view,
            wgpu::LoadOp::Clear(renderer::CLEAR_COLOR),
        );
        self.cache_build = Some(self.build);
    }

    /// Copy the four strips around the 3D view from the cache into the frame.
    fn copy_panels(&self, overlay: &mut OverlayContext<'_>, size: [u32; 2], scene_px: [u32; 4]) {
        let (tex, _) = self.cache.as_ref().unwrap();
        let [w, h] = size;
        let x0 = scene_px[0].min(w);
        let y0 = scene_px[1].min(h);
        let x1 = (x0 + scene_px[2]).min(w);
        let y1 = (y0 + scene_px[3]).min(h);
        let strips = [
            (0, 0, w, y0),             // top
            (0, y1, w, h - y1),        // bottom
            (0, y0, x0, y1 - y0),      // left
            (x1, y0, w - x1, y1 - y0), // right
        ];
        for (x, y, sw, sh) in strips {
            if sw == 0 || sh == 0 {
                continue;
            }
            let origin = wgpu::Origin3d { x, y, z: 0 };
            overlay.encoder.copy_texture_to_texture(
                wgpu::ImageCopyTexture {
                    texture: tex,
                    mip_level: 0,
                    origin,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::ImageCopyTexture {
                    texture: overlay.target,
                    mip_level: 0,
                    origin,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::Extent3d {
                    width: sw,
                    height: sh,
                    depth_or_array_layers: 1,
                },
            );
        }
    }
}
