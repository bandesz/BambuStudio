#include <catch2/catch.hpp>
#include <wx/app.h>
#include <wx/frame.h>
#include "slic3r/GUI/Widgets/SideButton.hpp"

TEST_CASE("Slice plate releases mouse capture before opening the grouping dialog", "[SideButton]")
{
    wxApp::SetInstance(new wxApp);
    wxInitializer init;
    REQUIRE(init.IsOk());
    wxFrame frame(nullptr, wxID_ANY, "Prepare");
    SideButton slice(&frame, "Slice plate");
    slice.SetSize(120, 32);

    int clicks = 0;
    slice.Bind(wxEVT_BUTTON, [&](wxCommandEvent &) {
        ++clicks;
        // On macOS a remaining capture redirects even a modal dialog's clicks.
        CHECK(wxWindow::GetCapture() == nullptr);
    });

    auto mouse = [&](wxEventType type) {
        wxMouseEvent event(type);
        event.SetEventObject(&slice);
        event.SetPosition({5, 5});
        slice.GetEventHandler()->ProcessEvent(event);
    };

    // The hover popup can repost a press without a matching release.
    mouse(wxEVT_LEFT_DOWN);
    mouse(wxEVT_LEFT_DOWN);
    mouse(wxEVT_LEFT_UP);
    CHECK(clicks == 1);
    CHECK_FALSE(slice.HasCapture());
}
