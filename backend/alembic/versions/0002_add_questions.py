# Add the tables for questions to the assistant

import sqlalchemy as sa
from sqlalchemy.dialects import postgresql

from alembic import op

revision = '0002'
down_revision = '0001'
branch_labels = None
depends_on = None


def upgrade() -> None:
    op.create_table(
        'questions',
        sa.Column('id', sa.Integer(), nullable=False),
        sa.Column('asked_by', sa.Integer(), nullable=True),
        sa.Column('follows', sa.Integer(), nullable=True),
        sa.Column('text', sa.String(length=500), nullable=False),
        sa.Column('status', sa.String(length=16), nullable=False),
        sa.Column('answer', sa.Text(), nullable=False),
        sa.Column('doubts', postgresql.JSONB(astext_type=sa.Text()), nullable=False),
        sa.Column('sources', postgresql.JSONB(astext_type=sa.Text()), nullable=False),
        sa.Column('detail', sa.String(length=1000), nullable=False),
        sa.Column('model', sa.String(length=1000), nullable=False),
        sa.Column(
            'asked_at', sa.DateTime(timezone=True), server_default=sa.text('now()'), nullable=False
        ),
        sa.Column('ended_at', sa.DateTime(timezone=True), nullable=True),
        sa.ForeignKeyConstraint(
            ['asked_by'],
            ['users.id'],
            name=op.f('fk_questions_asked_by_users'),
            ondelete='SET NULL',
        ),
        sa.ForeignKeyConstraint(
            ['follows'],
            ['questions.id'],
            name=op.f('fk_questions_follows_questions'),
            ondelete='SET NULL',
        ),
        sa.PrimaryKeyConstraint('id', name=op.f('pk_questions')),
    )
    op.create_table(
        'lookups',
        sa.Column('question_id', sa.Integer(), nullable=False),
        sa.Column('number', sa.Integer(), autoincrement=False, nullable=False),
        sa.Column('tool', sa.String(length=64), nullable=False),
        sa.Column('arguments', postgresql.JSONB(astext_type=sa.Text()), nullable=False),
        sa.Column('result', postgresql.JSONB(astext_type=sa.Text()), nullable=False),
        sa.ForeignKeyConstraint(
            ['question_id'],
            ['questions.id'],
            name=op.f('fk_lookups_question_id_questions'),
            ondelete='CASCADE',
        ),
        sa.PrimaryKeyConstraint('question_id', 'number', name=op.f('pk_lookups')),
    )


def downgrade() -> None:
    op.drop_table('lookups')
    op.drop_table('questions')
