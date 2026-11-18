"""Mock-only CATIA lifecycle checks: never connect to the engineer's session."""
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from pipe_ui import catia_environment as environment
from pipe_ui import catia_references as references


def bind_pycatia(monkeypatch, *, application=None, error=None):
    factory = Mock(side_effect=error, return_value=NS(com_object=application))
    monkeypatch.setitem(sys.modules, "pycatia", NS(catia=factory))
    return factory


def test_pycatia_connection_is_reused_without_a_second_dispatch(monkeypatch):
    application = NS(Documents=object(), Quit=Mock())
    factory = bind_pycatia(monkeypatch, application=application)
    fallback = Mock(side_effect=AssertionError("must not reconnect a ready session"))
    monkeypatch.setattr(environment, "_catia_client", fallback)
    assert environment._catia_application() is application
    factory.assert_called_once_with()
    fallback.assert_not_called()
    application.Quit.assert_not_called()


def test_dispatch_fallback_can_connect_or_auto_start_without_process_management(monkeypatch):
    bind_pycatia(monkeypatch, error=RuntimeError("wrapper unavailable"))
    application = NS(Documents=object(), Quit=Mock())
    client = NS(Dispatch=Mock(return_value=application))
    monkeypatch.setattr(environment, "_catia_client", lambda: client)
    assert environment._catia_application() is application
    client.Dispatch.assert_called_once_with("CATIA.Application")
    application.Quit.assert_not_called()


def test_failed_dispatch_reports_connection_and_automatic_start_failure(monkeypatch):
    bind_pycatia(monkeypatch, error=RuntimeError("wrapper unavailable"))
    client = NS(Dispatch=Mock(side_effect=RuntimeError("COM class not registered")))
    monkeypatch.setattr(environment, "_catia_client", lambda: client)
    with pytest.raises(RuntimeError, match="无法连接或自动启动.*Automation 注册.*COM class not registered"):
        environment._catia_application()


def test_not_ready_application_reports_dialogs_without_restarting_it(monkeypatch):
    application = NS(Documents=None, Quit=Mock())
    bind_pycatia(monkeypatch, application=application)
    fallback = Mock(side_effect=AssertionError("must not restart the connected session"))
    monkeypatch.setattr(environment, "_catia_client", fallback)
    with pytest.raises(RuntimeError, match="文档服务尚未就绪.*许可对话框"):
        environment._catia_application()
    fallback.assert_not_called()
    application.Quit.assert_not_called()


@pytest.mark.parametrize("active", [True, False])
def test_document_with_matching_absolute_path_is_reused_and_not_closed(tmp_path, active):
    source = tmp_path / "references.CATPart"
    document = NS(FullName=str(source), Name=source.name, Close=Mock())
    documents = NS(Count=1, Item=Mock(return_value=document), Open=Mock())
    application = NS(Documents=documents, ActiveDocument=document if active else None)
    result, owned = environment._source_document(application, source)
    assert result is document and owned is False
    documents.Open.assert_not_called()
    environment._close_if_owned(result, owned)
    document.Close.assert_not_called()


@pytest.mark.parametrize("full_name", ["", "references.CATPart"])
def test_unsaved_same_name_document_cannot_replace_explicit_file(tmp_path, full_name):
    source = tmp_path / "references.CATPart"
    existing = NS(FullName=full_name, Name=source.name, Close=Mock())
    opened = NS(FullName=str(source), Name=source.name, Close=Mock())
    documents = NS(Count=1, Item=Mock(return_value=existing), Open=Mock(return_value=opened))
    application = NS(Documents=documents, ActiveDocument=existing)
    result, owned = environment._source_document(application, source)
    assert result is opened and owned is True
    documents.Open.assert_called_once_with(str(source))
    environment._close_if_owned(result, owned)
    opened.Close.assert_called_once_with()
    existing.Close.assert_not_called()


def test_same_name_in_different_directory_cannot_replace_explicit_file(tmp_path):
    source = tmp_path / "selected" / "references.CATPart"
    existing = NS(FullName=str(tmp_path / "other" / source.name), Name=source.name)
    opened = object()
    documents = NS(Count=1, Item=Mock(return_value=existing), Open=Mock(return_value=opened))
    result, owned = environment._source_document(NS(Documents=documents, ActiveDocument=existing), source)
    assert result is opened and owned is True
    documents.Open.assert_called_once_with(str(source))


def test_open_error_reports_selected_file_and_underlying_reason(tmp_path):
    source = tmp_path / "references.CATPart"
    documents = NS(Count=0, Open=Mock(side_effect=RuntimeError("access denied")))
    with pytest.raises(RuntimeError, match="无法打开原生文档.*references.CATPart.*access denied"):
        environment._source_document(NS(Documents=documents), source)


@pytest.mark.parametrize("name,error", [("invalid.igs", ValueError), ("missing.CATPart", FileNotFoundError)])
def test_invalid_reference_path_is_rejected_before_connecting_catia(tmp_path, monkeypatch, name, error):
    connect = Mock(side_effect=AssertionError("invalid path must not start CATIA"))
    monkeypatch.setattr(references, "_catia_application", connect)
    with pytest.raises(error):
        references.inspect_references(str(tmp_path / name))
    connect.assert_not_called()
