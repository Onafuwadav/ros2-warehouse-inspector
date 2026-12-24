# Questions to the assistant and its answers

from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Request, status

from app.assistant import Assistant, QuestionProblem
from app.dependencies import Id, Limit, Offset, SessionDep, UserDep, get_user
from app.models import Question
from app.schemas import AssistantOut, QuestionIn, QuestionOut

router = APIRouter(tags=['questions'], dependencies=[Depends(get_user)])


# Raises HTTPException if there is no language model
def get_assistant(request: Request) -> Assistant:
    assistant = request.app.state.assistant
    if assistant is None:
        raise HTTPException(
            status.HTTP_503_SERVICE_UNAVAILABLE, 'The backend has no language model'
        )
    return assistant


AssistantDep = Annotated[Assistant, Depends(get_assistant)]


@router.get('/assistant')
async def describe_assistant(request: Request) -> AssistantOut:
    assistant = request.app.state.assistant
    return AssistantOut(model=assistant.model if assistant else None)


# The answer follows on /ws/dashboard, or can be asked for below
@router.post('/questions', response_model=QuestionOut, status_code=status.HTTP_201_CREATED)
async def ask(
    data: QuestionIn, session: SessionDep, assistant: AssistantDep, user: UserDep
) -> Question:
    if data.follows is not None and await session.get(Question, data.follows) is None:
        raise HTTPException(status.HTTP_404_NOT_FOUND, 'Question to go on from not found')
    try:
        return await assistant.ask(session, user.id, data)
    except QuestionProblem as e:
        raise HTTPException(status.HTTP_429_TOO_MANY_REQUESTS, str(e)) from e


# Newest first, those of every user. Like asking it needs the model, without one there is no page
@router.get('/questions', response_model=list[QuestionOut])
async def list_questions(
    session: SessionDep, assistant: AssistantDep, limit: Limit = 20, offset: Offset = 0
) -> list[Question]:
    return await assistant.list_newest(session, limit, offset)


@router.post('/questions/{question_id}/cancel', response_model=QuestionOut)
async def cancel_question(
    question_id: Id, session: SessionDep, assistant: AssistantDep
) -> Question:
    try:
        await assistant.cancel(question_id)
    except QuestionProblem as e:
        raise HTTPException(status.HTTP_409_CONFLICT, str(e)) from e
    return await session.get_one(Question, question_id)
