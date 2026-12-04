use std::sync::{Arc, LazyLock};

use bevy_egui::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Stroke,
    TextStyle, Visuals,
};

static FAMILY_SANS_MEDIUM: LazyLock<FontFamily> =
    LazyLock::new(|| FontFamily::Name("sans_medium".into()));
static FAMILY_SANS_BOLD: LazyLock<FontFamily> =
    LazyLock::new(|| FontFamily::Name("sans_bold".into()));
static FAMILY_MONO_MEDIUM: LazyLock<FontFamily> =
    LazyLock::new(|| FontFamily::Name("mono_medium".into()));
static FAMILY_MONO_SEMIBOLD: LazyLock<FontFamily> =
    LazyLock::new(|| FontFamily::Name("mono_semibold".into()));

/// Centralized Teenage Engineering OP-1 Field / TX-6 / EP-133 design tokens.
pub mod palette {
    use bevy_egui::egui::Color32;

    // Neutral surfaces
    pub const CHALK_BG: Color32 = Color32::from_rgb(0xF4, 0xF3, 0xEE);
    pub const PAPER_SURFACE: Color32 = Color32::from_rgb(0xFC, 0xFB, 0xF7);
    pub const PUTTY_SURFACE: Color32 = Color32::from_rgb(0xE5, 0xE3, 0xDB);
    pub const BORDER: Color32 = Color32::from_rgb(0xD1, 0xCF, 0xC6);
    pub const BORDER_STRONG: Color32 = Color32::from_rgb(0xB4, 0xB1, 0xA6);
    pub const CARBON_TEXT: Color32 = Color32::from_rgb(0x24, 0x24, 0x24);
    pub const GRAPHITE_TEXT: Color32 = Color32::from_rgb(0x6B, 0x6B, 0x65);

    // Expressive accents
    pub const SIGNAL_ORANGE: Color32 = Color32::from_rgb(0xFF, 0x5C, 0x28);
    pub const SIGNAL_ORANGE_DARK: Color32 = Color32::from_rgb(0xC9, 0x3D, 0x10);
    pub const ELECTRIC_BLUE: Color32 = Color32::from_rgb(0x34, 0x78, 0xD4);
    pub const ELECTRIC_BLUE_DARK: Color32 = Color32::from_rgb(0x23, 0x57, 0xA0);
    pub const INSTRUMENT_YELLOW: Color32 = Color32::from_rgb(0xF2, 0xC7, 0x44);
    pub const INSTRUMENT_YELLOW_TEXT: Color32 = Color32::from_rgb(0x87, 0x67, 0x09);
    pub const SAGE_GREEN: Color32 = Color32::from_rgb(0x91, 0xB6, 0x9B);
    pub const SAGE_GREEN_DARK: Color32 = Color32::from_rgb(0x32, 0x5E, 0x3E);
    pub const SIGNAL_RED: Color32 = Color32::from_rgb(0xD9, 0x4D, 0x45);
    pub const SIGNAL_RED_DARK: Color32 = Color32::from_rgb(0xA3, 0x2E, 0x28);
}

pub fn font_sans_regular(size: f32) -> FontId {
    FontId::new(size, FontFamily::Proportional)
}

pub fn font_sans_medium(size: f32) -> FontId {
    FontId::new(size, FAMILY_SANS_MEDIUM.clone())
}

pub fn font_sans_bold(size: f32) -> FontId {
    FontId::new(size, FAMILY_SANS_BOLD.clone())
}

pub fn font_mono_regular(size: f32) -> FontId {
    FontId::new(size, FontFamily::Monospace)
}

pub fn font_mono_medium(size: f32) -> FontId {
    FontId::new(size, FAMILY_MONO_MEDIUM.clone())
}

pub fn font_mono_semibold(size: f32) -> FontId {
    FontId::new(size, FAMILY_MONO_SEMIBOLD.clone())
}

pub fn install_fonts_and_theme(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();

    fonts.font_data.insert(
        "space_grotesk_regular".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../assets/fonts/SpaceGrotesk-Regular.ttf"
        ))),
    );
    fonts.font_data.insert(
        "space_grotesk_medium".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../assets/fonts/SpaceGrotesk-Medium.ttf"
        ))),
    );
    fonts.font_data.insert(
        "space_grotesk_bold".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../assets/fonts/SpaceGrotesk-Bold.ttf"
        ))),
    );
    fonts.font_data.insert(
        "ibm_plex_mono_regular".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../assets/fonts/IBMPlexMono-Regular.ttf"
        ))),
    );
    fonts.font_data.insert(
        "ibm_plex_mono_medium".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../assets/fonts/IBMPlexMono-Medium.ttf"
        ))),
    );
    fonts.font_data.insert(
        "ibm_plex_mono_semibold".to_owned(),
        Arc::new(FontData::from_static(include_bytes!(
            "../../assets/fonts/IBMPlexMono-SemiBold.ttf"
        ))),
    );

    fonts
        .families
        .get_mut(&FontFamily::Proportional)
        .unwrap()
        .insert(0, "space_grotesk_regular".to_owned());
    fonts
        .families
        .get_mut(&FontFamily::Monospace)
        .unwrap()
        .insert(0, "ibm_plex_mono_regular".to_owned());

    fonts.families.insert(
        FontFamily::Name("sans_medium".into()),
        vec![
            "space_grotesk_medium".to_owned(),
            "space_grotesk_regular".to_owned(),
        ],
    );
    fonts.families.insert(
        FontFamily::Name("sans_bold".into()),
        vec![
            "space_grotesk_bold".to_owned(),
            "space_grotesk_medium".to_owned(),
        ],
    );
    fonts.families.insert(
        FontFamily::Name("mono_medium".into()),
        vec![
            "ibm_plex_mono_medium".to_owned(),
            "ibm_plex_mono_regular".to_owned(),
        ],
    );
    fonts.families.insert(
        FontFamily::Name("mono_semibold".into()),
        vec![
            "ibm_plex_mono_semibold".to_owned(),
            "ibm_plex_mono_medium".to_owned(),
        ],
    );

    ctx.set_fonts(fonts);

    ctx.set_theme(egui::Theme::Light);
    let mut style = (*ctx.style_of(egui::Theme::Light)).clone();
    style.text_styles = [
        (TextStyle::Heading, font_sans_bold(16.0)),
        (TextStyle::Body, font_sans_regular(13.0)),
        (TextStyle::Monospace, font_mono_medium(12.5)),
        (TextStyle::Button, font_sans_medium(12.5)),
        (TextStyle::Small, font_mono_regular(10.5)),
    ]
    .into();

    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.button_padding = egui::vec2(10.0, 5.0);
    style.spacing.window_margin = Margin::same(12);
    style.spacing.interact_size = egui::vec2(32.0, 26.0);
    style.spacing.slider_width = 135.0;

    let mut visuals = Visuals::light();
    visuals.panel_fill = palette::CHALK_BG;
    visuals.window_fill = palette::PAPER_SURFACE;
    visuals.faint_bg_color = palette::PUTTY_SURFACE;
    visuals.extreme_bg_color = palette::PAPER_SURFACE;
    visuals.override_text_color = Some(palette::CARBON_TEXT);
    visuals.window_corner_radius = CornerRadius::same(4);
    visuals.menu_corner_radius = CornerRadius::same(4);
    visuals.window_stroke = Stroke::new(1.0, palette::BORDER);
    visuals.window_shadow = egui::Shadow::NONE;
    visuals.popup_shadow = egui::Shadow {
        offset: [0, 2],
        blur: 0,
        spread: 0,
        color: Color32::from_rgba_unmultiplied(0x24, 0x24, 0x24, 24),
    };

    visuals.widgets.noninteractive.bg_fill = palette::CHALK_BG;
    visuals.widgets.noninteractive.weak_bg_fill = palette::PUTTY_SURFACE;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, palette::BORDER);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, palette::CARBON_TEXT);
    visuals.widgets.noninteractive.corner_radius = CornerRadius::same(3);

    visuals.widgets.inactive.bg_fill = palette::PAPER_SURFACE;
    visuals.widgets.inactive.weak_bg_fill = palette::PUTTY_SURFACE;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, palette::BORDER);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, palette::CARBON_TEXT);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(3);

    visuals.widgets.hovered.bg_fill = palette::PUTTY_SURFACE;
    visuals.widgets.hovered.weak_bg_fill = palette::PUTTY_SURFACE;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0, palette::CARBON_TEXT);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0, palette::CARBON_TEXT);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(3);

    visuals.widgets.active.bg_fill = palette::PUTTY_SURFACE;
    visuals.widgets.active.weak_bg_fill = palette::BORDER;
    visuals.widgets.active.bg_stroke = Stroke::new(1.2, palette::SIGNAL_ORANGE);
    visuals.widgets.active.fg_stroke = Stroke::new(1.0, palette::CARBON_TEXT);
    visuals.widgets.active.corner_radius = CornerRadius::same(3);

    visuals.selection.bg_fill = palette::SIGNAL_ORANGE;
    visuals.selection.stroke = Stroke::new(1.0, palette::SIGNAL_ORANGE_DARK);

    style.visuals = visuals;
    ctx.set_style_of(egui::Theme::Light, style);
}
